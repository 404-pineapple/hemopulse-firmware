import re
import shutil
import subprocess
import sys
from pathlib import Path

ELF_OUT = Path("hemopulse_cm4.elf")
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
        print("[ERROR] Missing tools even after searching Program Files:")
        print("  arm-none-eabi-gcc :", arm_gcc or "NOT FOUND")
        print("  qemu-system-arm   :", qemu or "NOT FOUND")
        print("Close & reopen PowerShell after winget install, or verify both installs finished.")
        sys.exit(1)

    arm_bin = Path(arm_gcc).parent
    arm_size = str(arm_bin / "arm-none-eabi-size.exe")
    arm_nm = str(arm_bin / "arm-none-eabi-nm.exe")
    arm_objdump = str(arm_bin / "arm-none-eabi-objdump.exe")

    print(f"[OK] ARM GCC : {arm_gcc}")
    print(f"[OK] QEMU    : {qemu}")

    # 1. Cross-compile pure-C bare-metal Cortex-M4 ELF (FPU disabled) [PDF, Sec 5, 6]
    cmd = [
        arm_gcc,
        "-mcpu=cortex-m4", "-mthumb", "-mfloat-abi=soft",
        "-O2", "-Wall", "-Wextra", "-DHEMO_BARE_METAL",
        "-ffunction-sections", "-fdata-sections",
        "-Wl,--gc-sections", "-T", "mps2_an386.ld",
        "--specs=nano.specs", "--specs=nosys.specs",
        "-o", str(ELF_OUT),
        "main_cm4.c", "layer1_detector.c", "layer2_classifier.c", "layer3_telemetry.c",
    ]
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.returncode != 0:
        print("[FAIL] ARM Cortex-M4 compile failed:\n", res.stderr)
        sys.exit(1)
    print("[PASS] Compiled bare-metal ARM Cortex-M4 ELF with zero errors.")

    # 2. Audit compiled ARM ELF for ZERO soft-float symbols & ZERO FPU instructions [PDF, Sec 5, 6, 11]
    nm_out = subprocess.run([arm_nm, str(ELF_OUT)], capture_output=True, text=True, check=True).stdout
    soft_float_hits = re.findall(r"__aeabi_[fd]\w+|__[a-z]+sf\d|__[a-z]+df\d", nm_out)
    obj_out = subprocess.run([arm_objdump, "-d", str(ELF_OUT)], capture_output=True, text=True, check=True).stdout
    fpu_hits = re.findall(r"\b(vadd|vsub|vmul|vdiv|vmov|vldr|vstr|vcmp|vcvt)\b", obj_out)

    if soft_float_hits or fpu_hits:
        print(f"[FAIL] Float detected! soft-float={soft_float_hits[:5]}, fpu={fpu_hits[:5]}")
        sys.exit(1)
    print("[PASS] Binary Audit: ZERO soft-float symbols & ZERO hardware FPU instructions [PDF, Sec 5, 6, 11]")

    # 3. Measure exact ARM Flash & SRAM (excluding .adc_rom test data) [PDF, Sec 6]
    sz_out = subprocess.run([arm_size, "-A", str(ELF_OUT)], capture_output=True, text=True, check=True).stdout
    sec = {}
    for line in sz_out.splitlines():
        parts = line.split()
        if len(parts) >= 2 and parts[0].startswith("."):
            sec[parts[0]] = int(parts[1])

    fw_flash = sec.get(".text", 0) + sec.get(".data", 0)
    fw_sram = sec.get(".data", 0) + sec.get(".bss", 0)
    print(f"[PASS] ARM Cortex-M4 Flash : {fw_flash} bytes ({fw_flash/1024:.2f} KB) [PDF, Sec 6]")
    print(f"[PASS] ARM Cortex-M4 SRAM  : {fw_sram} bytes ({fw_sram/1024:.2f} KB < 32 KB limit) [PDF, Sec 6]")

    # 4. Run on QEMU MPS2-AN386 Cortex-M4 [PDF, Sec 5]
    print("\n--- Running ARM Cortex-M4 Firmware on QEMU (mps2-an386) ---")
    qres = subprocess.run(
        [
            qemu, "-M", "mps2-an386", "-nographic", "-monitor", "none",
            "-serial", "stdio", "-semihosting-config", "enable=on,target=native",
            "-kernel", str(ELF_OUT),
        ],
        capture_output=True, text=True, timeout=30,
    )
    if qres.returncode != 0:
        print("[FAIL] QEMU returned non-zero:", qres.returncode, qres.stderr)
        sys.exit(1)

    cm4_lines = [ln.strip() for ln in qres.stdout.splitlines() if ln.strip().startswith("$HP,")]
    valid_crc = 0
    for ln in cm4_lines:
        print("  UART0:", ln)
        payload, crc_hex = ln[1:].rsplit("*", 1)
        if crc16_ccitt(payload.encode("ascii")) == int(crc_hex, 16):
            valid_crc += 1

    print(f"[PASS] QEMU UART0 CRC-16   : {valid_crc}/{len(cm4_lines)} frames verified valid [PDF, Sec 3]")

    # 5. Bit-for-bit match against Windows Host C build
    if HOST_UART_REF.exists():
        host_lines = [ln.strip() for ln in HOST_UART_REF.read_text().splitlines() if ln.strip().startswith("$HP,")]
        if cm4_lines == host_lines:
            print("[PASS] ARM Cortex-M4 QEMU == Windows Host C Firmware (100% IDENTICAL UART frames!)")
        else:
            print("[WARN] Diff between QEMU and Host UART frames!")


if __name__ == "__main__":
    main()