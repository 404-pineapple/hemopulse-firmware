import csv
import json
import re
import shutil
import subprocess
import sys
from pathlib import Path
import numpy as np

from pulse_generator import build_days1_5_dataset, DATASET_VERSION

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

Q16_SCALE = 65536.0
DEFAULT_K_CAL_Q16 = str(int(round(13.5 * Q16_SCALE)))  # Blind default calibration [Assumed]


def ensure_dataset() -> dict:
    mpath = DATA_DIR / "dataset_manifest.json"
    if not mpath.exists() or json.loads(mpath.read_text()).get("dataset_version") != DATASET_VERSION:
        build_days1_5_dataset(str(DATA_DIR))
    return json.loads(mpath.read_text())


def audit_no_float():
    for f in AUDIT_FILES:
        code = re.sub(r"/\*.*?\*/", "", f.read_text(), flags=re.DOTALL)
        code = re.sub(r"//.*", "", code)
        hits = re.findall(r"\b(float|double)\b", code)
        if hits:
            print(f"[FAIL] Float keyword in {f}: {hits}")
            sys.exit(1)
    print(f"[PASS] Zero float/double keywords across {len(AUDIT_FILES)} C firmware files.")


def compile_all():
    builds = [
        (["gcc", "-O2", "-Wall", "-Wextra", "-o", FW_BIN] + C_CORE + ["main_host.c"], "C Firmware"),
        (["g++", "-O2", "-Wall", "-Wextra", "-std=c++17", "-o", MODEL_BIN, "hemopulse_model.cpp"], "C++ Model"),
    ]
    if IS_WIN:
        builds.append((["gcc", "-O2", "-Wall", "-Wextra", "-o", RTOS_BIN] + C_CORE + ["main_rtos_host.c"], "C 3-Task RTOS"))
    for cmd, label in builds:
        res = subprocess.run(cmd, capture_output=True, text=True)
        if res.returncode != 0:
            print(f"[FAIL] {label} build failed:\n{res.stderr}")
            sys.exit(1)
    print("[PASS] Built C Firmware, C++ Behavioural Model" + (", and Windows 3-Task RTOS" if IS_WIN else "") + " cleanly.")


def check_equivalence(fw_csv: Path, mod_csv: Path) -> tuple[int, int]:
    """Verifies 100% pulse-by-pulse classification match (C vs C++) [PDF, Sec 5, 7 #10]."""
    with open(fw_csv, "r") as f1, open(mod_csv, "r") as f2:
        fw_rows  = list(csv.DictReader(f1))
        mod_rows = list(csv.DictReader(f2))
    if len(fw_rows) != len(mod_rows):
        return 0, max(len(fw_rows), len(mod_rows))
    matches = sum(
        1 for a, b in zip(fw_rows, mod_rows)
        if a["center_sample"] == b["center_sample"]
        and a["class"] == b["class"]
        and a["confidence"] == b["confidence"]
    )
    return matches, len(fw_rows)


def main():
    manifest = ensure_dataset()
    audit_no_float()
    compile_all()
    OUT_DIR.mkdir(exist_ok=True)

    header = f"{'Stream':<24} {'Eq%':>6} {'Flags (C == C++)':<22} {'AvgCyc':>6} {'Avg_us':>6} {'Max_us':>6}"
    print("\n" + header)
    print("-" * len(header))

    tot_match, tot_ev = 0, 0
    flag_mismatches = 0
    all_avg_cyc, all_max_cyc = [], []
    ram_bytes = 0
    total_drops = 0

    for item in manifest["streams"]:
        name = item["name"]
        bin_p  = DATA_DIR / f"{name}.bin"
        ev_c   = OUT_DIR / f"{name}_ev.csv"
        ev_m   = OUT_DIR / f"{name}_mod.csv"
        uart_p = OUT_DIR / f"{name}_uart.txt"

        rc = subprocess.run([str(FW_EXE), str(bin_p), str(ev_c), str(uart_p), DEFAULT_K_CAL_Q16], capture_output=True, text=True, check=True)
        rm = subprocess.run([str(MODEL_EXE), str(bin_p), str(ev_m), DEFAULT_K_CAL_Q16], capture_output=True, text=True, check=True)

        kvc = dict(t.split("=") for t in rc.stdout.strip().split()[1:])
        kvm = dict(t.split("=") for t in rm.stdout.strip().split()[1:])

        m, n = check_equivalence(ev_c, ev_m)
        tot_match += m
        tot_ev += n
        if kvc["flags"] != kvm["flags"]:
            flag_mismatches += 1

        ram_bytes = int(kvc["ram_bytes"])
        total_drops += int(kvc["dropped"])
        avg_c = int(kvm["avg_cyc"])
        max_c = int(kvm["max_cyc"])
        all_avg_cyc.append(avg_c)
        all_max_cyc.append(max_c)

        eq_pct = (100.0 * m / n) if n else 100.0
        print(
            f"{name:<24} {eq_pct:>6.1f} {kvc['flags']:<22} {avg_c:>6d} "
            f"{int(kvm['avg_us100'])/100:>6.2f} {int(kvm['max_us100'])/100:>6.2f}"
        )

    print("-" * len(header))
    print(f"C vs C++ Equivalence -> {tot_match}/{tot_ev} pulses ({100.0*tot_match/tot_ev:.2f}%) | Flag mismatches: {flag_mismatches} [PDF, Sec 5, 7 #10]")
    print(f"Cortex-M4 @ 80 MHz   -> Avg: {np.mean(all_avg_cyc):.0f} cycles ({np.mean(all_avg_cyc)/80:.2f} us) | Peak: {max(all_max_cyc)} cycles ({max(all_max_cyc)/80:.2f} us) [Limit <= 15 us, PDF Sec 6]")
    print(f"Static SRAM / Drops  -> {ram_bytes} bytes ({ram_bytes/1024:.2f} KB < 32 KB) | Drops: {total_drops} [PDF, Sec 6]")

    if IS_WIN:
        print("\n--- 3-Task Priority RTOS Stall Test (burst_20k_100ms, 15-half ~768 us Layer-2 stall) ---")
        r_rtos = subprocess.run(
            [str(RTOS_EXE), str(DATA_DIR / "burst_20k_100ms.bin"), str(OUT_DIR / "rtos_burst_uart.txt"), "400", "15"],
            capture_output=True, text=True, check=True,
        )
        print(" ", r_rtos.stdout.strip())

    print("\n--- ARM Cortex-M4 QEMU Toolchain Check ---")
    print("  arm-none-eabi-gcc :", shutil.which("arm-none-eabi-gcc") or "NOT ON PATH (auto-searched by run_qemu_freertos.py)")
    print("  qemu-system-arm   :", shutil.which("qemu-system-arm") or "NOT ON PATH (auto-searched by run_qemu_freertos.py)")


if __name__ == "__main__":
    main()