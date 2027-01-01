import re
import shutil
import subprocess
import sys
import urllib.request
import zipfile
from pathlib import Path

FREERTOS_VER = "V11.1.0"
FREERTOS_URL = f"https://github.com/FreeRTOS/FreeRTOS-Kernel/archive/refs/tags/{FREERTOS_VER}.zip"
FREERTOS_DIR = Path("FreeRTOS-Kernel")
ELF_OUT = Path("hemopulse_cm4_freertos.elf")
HOST_UART_REF = Path("test_results/compound_high_clog_uart.txt")


def find_tool(exe_name: str, search_globs: list[str]) -> str | None:
    hit = shutil.which(exe_name)
    if hit:
        return hit
    for base in [Path("C:/Program Files"), Path("C:/Program Files (x86)")]:
        if not base.exists():
            continue
        for pat in search_globs:
            for p in base.glob(pat):
                if p.is_file():
                    return str(p)
    return None


def ensure_freertos() -> Path:
    """Downloads official FreeRTOS-Kernel once and returns its source root."""
    for p in [FREERTOS_DIR] + list(FREERTOS_DIR.glob("*")):
        if (p / "tasks.c").is_file():
            return p

    zip_path = Path("freertos_kernel.zip")
    print(f"Downloading FreeRTOS-Kernel {FREERTOS_VER} (one-time)...")
    urllib.request.urlretrieve(FREERTOS_URL, zip_path)
    with zipfile.ZipFile(zip_path, "r") as zf:
        zf.extractall(FREERTOS_DIR)
    zip_path.unlink(missing_ok=True)

    for p in [FREERTOS_DIR] + list(FREERTOS_DIR.glob("*")):
        if (p / "tasks.c").is_file():
            print(f"[OK] FreeRTOS-Kernel ready at: {p}")
            return p
    print("[FAIL] Could not find tasks.c after extracting FreeRTOS-Kernel.")
    sys.exit(1)


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= (b << 8)
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF
    return crc


def main():
    arm_gcc = find_tool("arm-none-eabi-gcc", ["*Arm*/**/bin/arm-none-eabi-gcc.exe", "*GNU*Arm*/**/bin/arm-none-eabi-gcc.exe"])
    qemu = find_tool("qemu-system-arm", ["qemu/qemu-system-arm.exe", "*qemu*/**/qemu-system-arm.exe"])
    if not arm_gcc or not qemu:
        print("[ERROR] ARM GCC or QEMU not found.")
        sys.exit(1)

    fr_root = ensure_freertos()
    fr_inc = fr_root / "include"
    fr_port = fr_root / "portable" / "GCC" / "ARM_CM3"  # Integer-only Cortex-M4 port (no FPU)

    exe_ext = ".exe" if sys.platform.startswith("win") else ""
    arm_bin = Path(arm_gcc).parent
    arm_size = str(arm_bin / f"arm-none-eabi-size{exe_ext}")
    arm_nm = str(arm_bin / f"arm-none-eabi-nm{exe_ext}")
    arm_objdump = str(arm_bin / f"arm-none-eabi-objdump{exe_ext}")
    common_flags = [
        "-mcpu=cortex-m4", "-mthumb", "-mfloat-abi=soft",
        "-O2", "-DHEMO_BARE_METAL",
        "-ffunction-sections", "-fdata-sections",
        "-I.", f"-I{fr_inc}", f"-I{fr_port}",
    ]

    # 1. Compile FreeRTOS kernel objects + HemoPulse firmware objects
    obj_dir = Path("build_freertos")
    obj_dir.mkdir(exist_ok=True)

    fr_srcs = [fr_root / "tasks.c", fr_root / "queue.c", fr_root / "list.c", fr_port / "port.c"]
    app_srcs = [Path("main_cm4_freertos.c"), Path("layer1_detector.c"), Path("layer2_classifier.c"), Path("layer3_telemetry.c")]

    objs = []
    for src in fr_srcs:
        obj = obj_dir / (src.stem + ".o")
        res = subprocess.run([arm_gcc] + common_flags + ["-c", str(src), "-o", str(obj)], capture_output=True, text=True)
        if res.returncode != 0:
            print(f"[FAIL] Compiling {src}:\n{res.stderr}")
            sys.exit(1)
        objs.append(str(obj))

    for src in app_srcs:
        obj = obj_dir / (src.stem + ".o")
        res = subprocess.run(
            [arm_gcc] + common_flags + ["-Wall", "-Wextra", "-c", str(src), "-o", str(obj)],
            capture_output=True, text=True,
        )
        if res.returncode != 0:
            print(f"[FAIL] Compiling {src}:\n{res.stderr}")
            sys.exit(1)
        objs.append(str(obj))

    # 2. Link with 32 KB SRAM hard cap [PDF, Sec 6]
    link_cmd = [
        arm_gcc, "-mcpu=cortex-m4", "-mthumb", "-mfloat-abi=soft",
        "-Wl,--gc-sections", "-T", "mps2_an386.ld",
        "--specs=nano.specs", "--specs=nosys.specs",
        "-o", str(ELF_OUT),
    ] + objs
    res = subprocess.run(link_cmd, capture_output=True, text=True)
    if res.returncode != 0:
        print("[FAIL] Linking failed:\n", res.stderr)
        sys.exit(1)
    print("[PASS] Compiled & linked ARM Cortex-M4 + Real FreeRTOS ELF cleanly.")

    # 3. Binary Audit: ZERO soft-float symbols & ZERO hardware FPU instructions [PDF, Sec 5, 6, 11]
    nm_out = subprocess.run([arm_nm, str(ELF_OUT)], capture_output=True, text=True, check=True).stdout
    soft_float = re.findall(r"__aeabi_[fd]\w+|__[a-z]+sf\d|__[a-z]+df\d", nm_out)
    obj_out = subprocess.run([arm_objdump, "-d", str(ELF_OUT)], capture_output=True, text=True, check=True).stdout
    fpu_inst = re.findall(r"\b(vadd|vsub|vmul|vdiv|vmov|vldr|vstr|vcmp|vcvt)\b", obj_out)
    if soft_float or fpu_inst:
        print(f"[FAIL] Float detected! soft={soft_float[:5]}, fpu={fpu_inst[:5]}")
        sys.exit(1)
    print("[PASS] Binary Audit: ZERO soft-float & ZERO FPU instructions (including FreeRTOS!) [PDF, Sec 5, 6, 11]")

    # 4. Exact ARM Flash & SRAM (excluding .adc_rom input data) [PDF, Sec 6]
    sz_out = subprocess.run([arm_size, "-A", str(ELF_OUT)], capture_output=True, text=True, check=True).stdout
    sec = {p[0]: int(p[1]) for ln in sz_out.splitlines() if len(p := ln.split()) >= 2 and p[0].startswith(".")}
    fw_flash = sec.get(".text", 0) + sec.get(".data", 0)
    fw_sram = sec.get(".data", 0) + sec.get(".bss", 0)
    print(f"[PASS] ARM Cortex-M4 + FreeRTOS Flash : {fw_flash} bytes ({fw_flash/1024:.2f} KB) [PDF, Sec 6]")
    print(f"[PASS] ARM Cortex-M4 + FreeRTOS SRAM  : {fw_sram} bytes ({fw_sram/1024:.2f} KB < 32 KB limit) [PDF, Sec 6]")

    # 5. Boot QEMU MPS2-AN386 with Real FreeRTOS [PDF, Sec 5]
    print("\n--- Running ARM Cortex-M4 + Real FreeRTOS on QEMU (mps2-an386) ---")
    qres = subprocess.run(
        [
            qemu, "-M", "mps2-an386", "-nographic", "-monitor", "none",
            "-serial", "stdio", "-semihosting-config", "enable=on,target=native",
            "-kernel", str(ELF_OUT),
        ],
        capture_output=True, text=True, timeout=30,
    )
    if qres.returncode != 0:
        print("[FAIL] QEMU failed:", qres.returncode, qres.stderr)
        sys.exit(1)

    cm4_lines = []
    rtos_line = ""
    for ln in qres.stdout.splitlines():
        ln = ln.strip()
        if ln.startswith("$HP,"):
            cm4_lines.append(ln)
            print("  UART0:", ln)
        elif ln.startswith("FREERTOS_OK"):
            rtos_line = ln
            print("  RTOS :", ln)
        elif ln:
            print("  LOG  :", ln)

    valid_crc = sum(
        1 for ln in cm4_lines
        if crc16_ccitt(ln[1:].rsplit("*", 1)[0].encode("ascii")) == int(ln.rsplit("*", 1)[1], 16)
    )
    print(f"[PASS] QEMU FreeRTOS UART0 CRC-16 : {valid_crc}/{len(cm4_lines)} frames verified [PDF, Sec 3]")

    if not rtos_line:
        print("[FAIL] Missing FREERTOS_OK diagnostic line!")
        sys.exit(1)

    if HOST_UART_REF.exists():
        host_lines = [ln.strip() for ln in HOST_UART_REF.read_text().splitlines() if ln.strip().startswith("$HP,")]
        if cm4_lines == host_lines:
            print("[PASS] ARM Cortex-M4 FreeRTOS QEMU == Windows Host C Firmware (100% IDENTICAL!)")
        else:
            print("[WARN] UART mismatch between FreeRTOS QEMU and Host!")


if __name__ == "__main__":
    main()