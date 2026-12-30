import csv
import json
import re
import subprocess
import sys
from pathlib import Path
import numpy as np

from pulse_generator import build_days1_5_dataset, FS_HZ

C_CORE = ["layer1_detector.c", "layer2_classifier.c", "layer3_telemetry.c"]
AUDIT_FILES = [Path("hemopulse_shared.h")] + [
    Path(f) for f in C_CORE + ["main_host.c", "main_rtos_host.c", "main_cm4_freertos.c"]
]
FW_EXE    = Path("hemopulse_fw.exe" if sys.platform.startswith("win") else "./hemopulse_fw")
RTOS_EXE  = Path("hemopulse_rtos.exe" if sys.platform.startswith("win") else "./hemopulse_rtos")
MODEL_EXE = Path("hemopulse_model.exe" if sys.platform.startswith("win") else "./hemopulse_model")
DATA_DIR  = Path("dataset")
OUT_DIR   = Path("test_results")

CLUSTER_GAP_SAMPLES = int(14e-6 * FS_HZ)  # 14 us coincidence cluster window [Assumed]
MATCH_TOL_SAMPLES   = int(20e-6 * FS_HZ)  # +/- 20 us match tolerance [Assumed]
Q16_SCALE = 65536.0
CORE_MHZ  = 80.0                          # 80 MHz reference clock [PDF, Sec 6]


def audit_and_build():
    for f in AUDIT_FILES:
        code = re.sub(r"/\*.*?\*/", "", f.read_text(), flags=re.DOTALL)
        code = re.sub(r"//.*", "", code)
        hits = re.findall(r"\b(float|double)\b", code)
        if hits:
            print(f"[FAIL] Float keyword in {f}: {hits}")
            sys.exit(1)

    builds = [
        (["gcc", "-O2", "-Wall", "-Wextra", "-o", "hemopulse_fw.exe"] + C_CORE + ["main_host.c"], "C Firmware"),
        (["gcc", "-O2", "-Wall", "-Wextra", "-o", "hemopulse_rtos.exe"] + C_CORE + ["main_rtos_host.c"], "C Host RTOS"),
        (["g++", "-O2", "-Wall", "-Wextra", "-std=c++17", "-o", "hemopulse_model.exe", "hemopulse_model.cpp"], "C++ Model"),
    ]
    for cmd, label in builds:
        res = subprocess.run(cmd, capture_output=True, text=True)
        if res.returncode != 0:
            print(f"[FAIL] {label}:\n{res.stderr}")
            sys.exit(1)
    print(f"[PASS] Zero-float audit ({len(AUDIT_FILES)} files) + clean host/C++ build.")


def load_gt_events(gt_csv: Path):
    rows = list(csv.DictReader(open(gt_csv, "r")))
    rows.sort(key=lambda r: int(r["sample_idx"]))
    clusters = []
    for r in rows:
        idx = int(r["sample_idx"])
        if not clusters or (idx - int(clusters[-1][-1]["sample_idx"])) > CLUSTER_GAP_SAMPLES:
            clusters.append([r])
        else:
            clusters[-1].append(r)

    gt_list = []
    for cl in clusters:
        center = sum(int(r["sample_idx"]) for r in cl) // len(cl)
        if len(cl) >= 2:
            true_cls = "COINCIDENT"
        else:
            r = cl[0]
            if int(r["is_off_axis"]) == 1:
                true_cls = "OFF_AXIS"
            elif r["class"] in ("RBC", "RBC_FRAG"):
                true_cls = "RBC"
            elif r["class"] in ("PLT", "GIANT_PLT"):
                true_cls = "PLT"
            elif r["class"] == "AMBIGUOUS":
                true_cls = "UNKNOWN"
            else:
                true_cls = "COINCIDENT"
        gt_list.append((center, true_cls))
    return gt_list


def evaluate_acc_and_eq(gt_list: list, fw_csv: Path, mod_csv: Path):
    fw_rows  = list(csv.DictReader(open(fw_csv, "r")))
    mod_rows = list(csv.DictReader(open(mod_csv, "r")))

    eq_m = sum(
        1 for a, b in zip(fw_rows, mod_rows)
        if a["center_sample"] == b["center_sample"]
        and a["class"] == b["class"]
        and a["confidence"] == b["confidence"]
    ) if len(fw_rows) == len(mod_rows) else 0

    used_gt = set()
    matched, ok_l2, ok_base = 0, 0, 0
    for row in fw_rows:
        d_c = int(row["center_sample"])
        best_i, best_dist = None, MATCH_TOL_SAMPLES + 1
        for i, (g_c, _) in enumerate(gt_list):
            if i in used_gt:
                continue
            dist = abs(d_c - g_c)
            if dist <= MATCH_TOL_SAMPLES and dist < best_dist:
                best_dist = dist
                best_i = i
        if best_i is not None:
            used_gt.add(best_i)
            matched += 1
            t_cls = gt_list[best_i][1]
            if row["class"] == t_cls:
                ok_l2 += 1
            if row["baseline_class"] == t_cls:
                ok_base += 1

    acc_l2 = 100.0 * ok_l2 / matched if matched else 0.0
    acc_b  = 100.0 * ok_base / matched if matched else 0.0
    return acc_l2, acc_b, eq_m, max(len(fw_rows), len(mod_rows))


def compute_error_budget(bin_path: Path, det_csv: Path, k_cal: float, mcv_q: float, rdw_q: float, mpv_q: float):
    raw = np.fromfile(bin_path, dtype=np.uint16)
    ch1 = raw[0::2].astype(np.float64)
    ch2 = raw[1::2].astype(np.float64)
    dets = list(csv.DictReader(open(det_csv, "r")))

    err_h, err_w, err_e, err_opt, err_v = [], [], [], [], []
    rbc_v, plt_v = [], []
    for row in dets:
        s0, s1 = int(row["start_sample"]), int(row["end_sample"]) + 1
        b1, b2 = int(row["base1_q16"]) / Q16_SCALE, int(row["base2_q16"]) / Q16_SCALE
        d1, d2 = ch1[s0:s1] - b1, ch2[s0:s1] - b2
        if len(d1) == 0:
            continue
        h1_f = max(float(np.max(d1)), 1.0)
        h2_f = max(float(np.max(d2)), 0.0)
        w_f  = len(d1) * 0.2
        e_f  = (float(np.sum(np.maximum(d1, 0.0))) * 0.2) / h1_f
        opt_f = h2_f / h1_f
        vol_f = h1_f / k_cal

        err_h.append(abs((int(row["h1_q16"]) / Q16_SCALE) - h1_f) / h1_f * 100.0)
        err_w.append(abs((int(row["width_us_q16"]) / Q16_SCALE) - w_f))
        err_e.append(abs((int(row["eff_w_us_q16"]) / Q16_SCALE) - e_f))
        err_opt.append(abs((int(row["opt_ratio_q16"]) / Q16_SCALE) - opt_f))
        err_v.append(abs((int(row["vol_fl_q16"]) / Q16_SCALE) - vol_f))

        if row["class"] == "RBC" and int(row["confidence"]) >= 90:
            rbc_v.append(vol_f)
        elif row["class"] == "PLT":
            plt_v.append(vol_f)

    mcv_f = float(np.mean(rbc_v)) if rbc_v else 0.0
    rdw_f = (float(np.std(rbc_v)) / mcv_f * 100.0) if mcv_f > 0 else 0.0
    mpv_f = float(np.mean(plt_v)) if plt_v else 0.0
    return {
        "h1_pct": float(np.mean(err_h)),
        "w_us": float(np.mean(err_w)),
        "e_us": float(np.mean(err_e)),
        "opt": float(np.mean(err_opt)),
        "vol_fl": float(np.mean(err_v)),
        "mcv_err": abs(mcv_q - mcv_f),
        "rdw_err": abs(rdw_q - rdw_f),
        "mpv_err": abs(mpv_q - mpv_f),
    }


def main():
    if not (DATA_DIR / "dataset_manifest.json").exists():
        build_days1_5_dataset(str(DATA_DIR))

    print("=========================================================================")
    print("  HEMOPULSE FINAL VERIFICATION & LIVE ARM CORTEX-M4 FREERTOS DEMO")
    print("=========================================================================")
    audit_and_build()
    OUT_DIR.mkdir(exist_ok=True)
    manifest = json.loads((DATA_DIR / "dataset_manifest.json").read_text())

    l2_accs, base_accs, avg_cycs, max_cycs = [], [], [], []
    tot_eq, tot_ev, tot_drops, flag_diff = 0, 0, 0, 0
    eb_args = None

    for item in manifest["streams"]:
        name = item["name"]
        bin_p  = DATA_DIR / f"{name}.bin"
        gt_p   = DATA_DIR / f"{name}_gt.csv"
        ev_c   = OUT_DIR / f"{name}_ev.csv"
        ev_m   = OUT_DIR / f"{name}_mod.csv"
        uart_p = OUT_DIR / f"{name}_uart.txt"

        k_cal = 13.5
        if item.get("params_override") and "k_cal_counts_per_fl" in item["params_override"]:
            k_cal = float(item["params_override"]["k_cal_counts_per_fl"])
        k_q16 = str(int(round(k_cal * Q16_SCALE)))

        rc = subprocess.run([str(FW_EXE), str(bin_p), str(ev_c), str(uart_p), k_q16], capture_output=True, text=True, check=True)
        rm = subprocess.run([str(MODEL_EXE), str(bin_p), str(ev_m), k_q16], capture_output=True, text=True, check=True)
        kvc = dict(t.split("=") for t in rc.stdout.strip().split()[1:])
        kvm = dict(t.split("=") for t in rm.stdout.strip().split()[1:])

        acc_l2, acc_b, eq_m, eq_n = evaluate_acc_and_eq(load_gt_events(gt_p), ev_c, ev_m)
        l2_accs.append(acc_l2)
        base_accs.append(acc_b)
        tot_eq += eq_m
        tot_ev += eq_n
        tot_drops += int(kvc["dropped"])
        if kvc["flags"] != kvm["flags"]:
            flag_diff += 1
        avg_cycs.append(int(kvm["avg_cyc"]))
        max_cycs.append(int(kvm["max_cyc"]))

        if name == "normal_medN":
            eb_args = (
                bin_p, ev_c, k_cal,
                int(kvc["mcv_q16"]) / Q16_SCALE,
                int(kvc["rdw_q16"]) / Q16_SCALE,
                int(kvc["mpv_q16"]) / Q16_SCALE,
            )

    eb = compute_error_budget(*eb_args)
    avg_c = float(np.mean(avg_cycs))
    peak_c = max(max_cycs)
    avg_us = avg_c / CORE_MHZ
    peak_us = peak_c / CORE_MHZ

    # Layer 2 CPU load at 80 MHz [PDF, Sec 6]: 10k sustained & 20k burst [Assumed cycle model]
    l2_cpu_10k = (avg_c * 10_000.0) / (CORE_MHZ * 1e6) * 100.0
    l2_cpu_20k = (avg_c * 20_000.0) / (CORE_MHZ * 1e6) * 100.0

    # Host 3-Task RTOS 20k Burst Stall Test
    r_rtos = subprocess.run(
        [str(RTOS_EXE), str(DATA_DIR / "burst_20k_100ms.bin"), str(OUT_DIR / "rtos_burst_uart.txt"), "400", "15"],
        capture_output=True, text=True, check=True,
    ).stdout.strip()

    # Live ARM Cortex-M4 + Real FreeRTOS QEMU Compound-Condition Demo [PDF, Sec 5, 9]
    print("\n--- LIVE ARM CORTEX-M4 + REAL FREERTOS QEMU DEMO (compound_high_clog) ---")
    q_res = subprocess.run([sys.executable, "run_qemu_freertos.py"], capture_output=True, text=True, check=True)
    print(q_res.stdout.strip())

    # Print & save consolidated report scorecard
    report = "\n".join([
        "\n=========================================================================",
        "  FINAL SUBMISSION SCORECARD (COPY DIRECTLY TO 1-PAGE TECHNICAL REPORT)",
        "=========================================================================",
        f"  Dataset Coverage     : {len(manifest['streams'])} streams (8 conditions x 3 noise + compound/burst/domain-shift)",
        f"  Accuracy (Adaptive)  : {np.mean(l2_accs):.1f}% avg  vs.  Classical Baseline: {np.mean(base_accs):.1f}% avg (+{np.mean(l2_accs)-np.mean(base_accs):.1f}%)",
        f"  C vs C++ Equivalence : {tot_eq}/{tot_ev} pulses ({100.0*tot_eq/tot_ev:.2f}%) | Flag mismatches: {flag_diff}",
        f"  Dropped Pulses       : {tot_drops} across {tot_ev} events (Host RTOS burst stall: {r_rtos})",
        f"  L2 Latency @ 80 MHz  : Avg {avg_c:.0f} cyc ({avg_us:.2f} us) | Peak {peak_c} cyc ({peak_us:.2f} us) [Limit <= 15 us]",
        f"  L2 CPU Load @ 80 MHz : {l2_cpu_10k:.2f}% @ 10k events/s sustained | {l2_cpu_20k:.2f}% @ 20k events/s burst",
        f"  Q16 vs f64 Budget    : H1 {eb['h1_pct']:.2f}% | W {eb['w_us']:.3f} us | E {eb['e_us']:.3f} us | Opt {eb['opt']:.4f} | Vol {eb['vol_fl']:.2f} fL",
        f"  Indices Q16 Error    : MCV err {eb['mcv_err']:.2f} fL | RDW err {eb['rdw_err']:.2f}% | MPV err {eb['mpv_err']:.2f} fL",
        "=========================================================================",
    ])
    print(report)
    Path("final_report_metrics.txt").write_text(report + "\n\nQEMU OUTPUT:\n" + q_res.stdout)
    print("Saved scorecard to 'final_report_metrics.txt'.")


if __name__ == "__main__":
    main()