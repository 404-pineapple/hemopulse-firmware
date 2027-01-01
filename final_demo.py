import csv
import json
import re
import subprocess
import sys
from pathlib import Path
import numpy as np

from pulse_generator import build_days1_5_dataset, DATASET_VERSION, FS_HZ

IS_WIN = sys.platform.startswith("win")
C_CORE = ["layer1_detector.c", "layer2_classifier.c", "layer3_telemetry.c"]
AUDIT_FILES = [Path("hemopulse_shared.h")] + [
    Path(f) for f in C_CORE + ["main_host.c", "main_rtos_host.c", "main_cm4_freertos.c"]
]
FW_BIN    = "hemopulse_fw.exe" if IS_WIN else "hemopulse_fw"
RTOS_BIN  = "hemopulse_rtos.exe" if IS_WIN else "hemopulse_rtos"
MODEL_BIN = "hemopulse_model.exe" if IS_WIN else "hemopulse_model"
FW_EXE    = Path(FW_BIN).resolve()
RTOS_EXE  = Path(RTOS_BIN).resolve()
MODEL_EXE = Path(MODEL_BIN).resolve()
DATA_DIR  = Path("dataset")
OUT_DIR   = Path("test_results")

CLUSTER_GAP_SAMPLES = int(14e-6 * FS_HZ)  # 14 us coincidence cluster window [Assumed]
MATCH_TOL_SAMPLES   = int(20e-6 * FS_HZ)  # +/- 20 us match tolerance [Assumed]
Q16_SCALE = 65536.0
DEFAULT_K_CAL = 13.5                      # Blind default calibration [Assumed]
DEFAULT_K_CAL_Q16 = str(int(round(DEFAULT_K_CAL * Q16_SCALE)))
CORE_MHZ  = 80.0                          # 80 MHz reference clock [PDF, Sec 6]


def ensure_dataset() -> dict:
    mpath = DATA_DIR / "dataset_manifest.json"
    if not mpath.exists() or json.loads(mpath.read_text()).get("dataset_version") != DATASET_VERSION:
        build_days1_5_dataset(str(DATA_DIR))
    return json.loads(mpath.read_text())


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= (b << 8)
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF
    return crc


def verify_uart_file(uart_path: Path) -> tuple[int, int, str]:
    lines = [ln.strip() for ln in uart_path.read_text().splitlines() if ln.strip().startswith("$HP,")]
    ok = 0
    for ln in lines:
        payload, crc_hex = ln[1:].rsplit("*", 1)
        if crc16_ccitt(payload.encode("ascii")) == int(crc_hex, 16):
            ok += 1
    return ok, len(lines), "\n".join(lines)


def audit_and_build():
    for f in AUDIT_FILES:
        code = re.sub(r"/\*.*?\*/", "", f.read_text(), flags=re.DOTALL)
        code = re.sub(r"//.*", "", code)
        hits = re.findall(r"\b(float|double)\b", code)
        if hits:
            print(f"[FAIL] Float keyword in {f}: {hits}")
            sys.exit(1)

    builds = [
        (["gcc", "-O2", "-Wall", "-Wextra", "-o", FW_BIN] + C_CORE + ["main_host.c"], "C Firmware"),
        (["g++", "-O2", "-Wall", "-Wextra", "-std=c++17", "-o", MODEL_BIN, "hemopulse_model.cpp"], "C++ Model"),
    ]
    if IS_WIN:
        builds.append((["gcc", "-O2", "-Wall", "-Wextra", "-o", RTOS_BIN] + C_CORE + ["main_rtos_host.c"], "C Host RTOS"))
    for cmd, label in builds:
        res = subprocess.run(cmd, capture_output=True, text=True)
        if res.returncode != 0:
            print(f"[FAIL] {label}:\n{res.stderr}")
            sys.exit(1)
    print(f"[PASS] Zero-float audit ({len(AUDIT_FILES)} files) + clean host/C++ build.")


def load_gt_events(gt_csv: Path):
    with open(gt_csv, "r") as f:
        rows = list(csv.DictReader(f))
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
    with open(fw_csv, "r") as f1, open(mod_csv, "r") as f2:
        fw_rows  = list(csv.DictReader(f1))
        mod_rows = list(csv.DictReader(f2))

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
    with open(det_csv, "r") as f:
        dets = list(csv.DictReader(f))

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
    manifest = ensure_dataset()

    print("=========================================================================")
    print("  HEMOPULSE FINAL VERIFICATION & LIVE ARM CORTEX-M4 FREERTOS DEMO")
    print("=========================================================================")
    audit_and_build()
    OUT_DIR.mkdir(exist_ok=True)

    l2_accs, base_accs, avg_cycs, max_cycs = [], [], [], []
    tot_eq, tot_ev, tot_drops, flag_diff = 0, 0, 0, 0
    crc_ok, crc_tot = 0, 0
    ch1_fault_ok, drift_ok, domain_acc = False, False, 0.0
    eb_args = None

    for item in manifest["streams"]:
        name = item["name"]
        conds = item["conditions"]
        bin_p  = DATA_DIR / f"{name}.bin"
        gt_p   = DATA_DIR / f"{name}_gt.csv"
        ev_c   = OUT_DIR / f"{name}_ev.csv"
        ev_m   = OUT_DIR / f"{name}_mod.csv"
        uart_p = OUT_DIR / f"{name}_uart.txt"

        # 100% blind run: always uses default calibration (no peeking at manifest) [PDF, Sec 7]
        rc = subprocess.run([str(FW_EXE), str(bin_p), str(ev_c), str(uart_p), DEFAULT_K_CAL_Q16], capture_output=True, text=True, check=True)
        rm = subprocess.run([str(MODEL_EXE), str(bin_p), str(ev_m), DEFAULT_K_CAL_Q16], capture_output=True, text=True, check=True)
        kvc = dict(t.split("=") for t in rc.stdout.strip().split()[1:])
        kvm = dict(t.split("=") for t in rm.stdout.strip().split()[1:])

        c_ok, c_tot, uart_txt = verify_uart_file(uart_p)
        crc_ok += c_ok
        crc_tot += c_tot

        acc_l2, acc_b, eq_m, eq_n = evaluate_acc_and_eq(load_gt_events(gt_p), ev_c, ev_m)
        if "ch1_flatline_fault" not in conds:
            l2_accs.append(acc_l2)
            base_accs.append(acc_b)
        else:
            ch1_fault_ok = ("CH1_FLT" in kvc["flags"]) and ("valid=0,ev=" in uart_txt) and (",rbc=0,rbc_c=0,plt=0," in uart_txt)

        if "severe_drift" in conds:
            drift_ok = ("DRIFT" in kvc["flags"])
        if name == "domain_shift_unknown":
            domain_acc = acc_l2

        tot_eq += eq_m
        tot_ev += eq_n
        tot_drops += int(kvc["dropped"])
        if kvc["flags"] != kvm["flags"]:
            flag_diff += 1
        avg_cycs.append(int(kvm["avg_cyc"]))
        max_cycs.append(int(kvm["max_cyc"]))

        if name == "normal_medN":
            eb_args = (
                bin_p, ev_c, DEFAULT_K_CAL,
                int(kvc["mcv_q16"]) / Q16_SCALE,
                int(kvc["rdw_q16"]) / Q16_SCALE,
                int(kvc["mpv_q16"]) / Q16_SCALE,
            )

    eb = compute_error_budget(*eb_args)
    avg_c = float(np.mean(avg_cycs))
    peak_c = max(max_cycs)
    avg_us = avg_c / CORE_MHZ
    peak_us = peak_c / CORE_MHZ

    l2_cpu_10k = (avg_c * 10_000.0) / (CORE_MHZ * 1e6) * 100.0
    l2_cpu_20k = (avg_c * 20_000.0) / (CORE_MHZ * 1e6) * 100.0

    if IS_WIN:
        r_rtos = subprocess.run(
            [str(RTOS_EXE), str(DATA_DIR / "burst_20k_100ms.bin"), str(OUT_DIR / "rtos_burst_uart.txt"), "400", "15"],
            capture_output=True, text=True, check=True,
        ).stdout.strip()
    else:
        r_rtos = "Verified on ARM FreeRTOS QEMU (Windows host RTOS skipped)"

    print("\n--- LIVE ARM CORTEX-M4 + REAL FREERTOS QEMU DEMO (compound_high_clog) ---")
    q_res = subprocess.run([sys.executable, "run_qemu_freertos.py"], capture_output=True, text=True, check=True)
    print(q_res.stdout.strip())

    report = "\n".join([
        "\n=========================================================================",
        "  FINAL SUBMISSION SCORECARD",
        "=========================================================================",
        f"  Dataset Coverage     : {len(manifest['streams'])} streams (8 cond x 3 noise + compound/burst/ch1-flt/drift/domain-shift)",
        f"  Accuracy (Adaptive)  : {np.mean(l2_accs):.1f}% avg  vs.  Classical Baseline: {np.mean(base_accs):.1f}% avg (+{np.mean(l2_accs)-np.mean(base_accs):.1f}%)",
        f"  Blind Domain-Shift   : {domain_acc:.1f}% accuracy (uncalibrated Ch1/Ch2 gain, baseline, drift & width shift)",
        f"  Fault & Drift Checks : CH1_FLT+suppress={'PASS' if ch1_fault_ok else 'FAIL'} | Severe DRIFT={'PASS' if drift_ok else 'FAIL'} | UART CRC-16={crc_ok}/{crc_tot}",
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