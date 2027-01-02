# HemoPulse — Real-Time Fixed-Point Impedance & Optical Pulse Analysis

Pure-C bare-metal firmware with **FreeRTOS** (**ARM Cortex-M4** on **QEMU `mps2-an386`** `[PDF, Sec 5]`) and a bit-exact **C++ behavioural model** (`[PDF, Sec 2, 5]`) for real-time dual-channel `5 MSPS` RBC/platelet pulse isolation, classification, and anomaly detection (`[PDF, Sec 1, 2, 4]`).

> **Disclaimer (`[PDF, Sec 1, 11]`):** This is an academic embedded-systems prototype only. No clinical or diagnostic claims are made.

---

## 1. Quick Start (One-Command Full Verification)

Run the master verification suite from the repository root:

```bash
python final_demo.py
```

This single command automatically:
1. Generates all **29** synthetic test streams (`[Assumed]`, exceeding `>= 6` conditions x `>= 3` noise levels `[PDF, Sec 9]`) in `dataset/`.
2. Audits all **7** C firmware files for **zero `float`/`double` keywords** (`[PDF, Sec 5, 6, 11]`).
3. Compiles the host C firmware (`hemopulse_fw`), C++ behavioural model (`hemopulse_model`), and (on Windows) the 3-task host RTOS runner (`hemopulse_rtos`).
4. Runs all 29 streams **100% blindly** (no peeking at `dataset_manifest.json` or `*_gt.csv`) and verifies `100.00%` C-vs-C++ equivalence (`[PDF, Sec 5, 7]`), `100%` UART CRC-16 validity (`[PDF, Sec 3]`), `CH1_FLT` count suppression (`[PDF, Sec 4]`), severe `DRIFT` detection, blind domain-shift accuracy (`[PDF, Sec 7]`), and the `Q16.16` vs. `float64` error budget (`[PDF, Sec 7]`).
5. Auto-downloads **FreeRTOS-Kernel `V11.1.0`** (`[Assumed]`) once, cross-compiles the ARM Cortex-M4 `.elf`, audits it for **zero soft-float symbols & zero FPU instructions** (`[PDF, Sec 5, 6, 11]`), verifies `< 32 KB` SRAM (`[PDF, Sec 6]`), boots **QEMU (`mps2-an386`)** (`[PDF, Sec 5]`), confirms `100%` UART0 parity with the host build, and saves the consolidated scorecard to `final_report_metrics.txt`.

Individual verification scripts can also be run directly:

```bash
python test_bench.py          # Zero-float audit, C/C++ equivalence & 20k burst RTOS stall test
python run_qemu_freertos.py   # ARM Cortex-M4 + FreeRTOS ELF audit & live QEMU UART0 demo
```

---

## 2. Prerequisites & Setup Notes

| Tool | Purpose | Required? |
| --- | --- | --- |
| **Python 3.10+** + **`numpy`** | Synthetic generator, test bench, error budget & QEMU runner | **Yes** |
| **`gcc`** & **`g++`** (C11 / C++17) | Builds host C firmware (`hemopulse_fw`), C++ model (`hemopulse_model`), and Windows RTOS runner | **Yes** |
| **`arm-none-eabi-gcc`** (GNU Arm Embedded Toolchain) | Cross-compiles bare-metal ARM Cortex-M4 + FreeRTOS `.elf` & runs binary float/size audits | **Yes** (for QEMU) |
| **`qemu-system-arm`** | Emulates ARM Cortex-M4 (`mps2-an386`) with real FreeRTOS & UART0 | **Yes** (for QEMU) |

### Important Notes Before Running
* **First-time internet access:** `run_qemu_freertos.py` downloads official **FreeRTOS-Kernel `V11.1.0`** (`~3 MB` `[Assumed]`) into `FreeRTOS-Kernel/` once and caches it locally for all future runs.
* **IDE red squiggles on FreeRTOS headers:** Before running `run_qemu_freertos.py`, editors like VS Code may underline `#include "FreeRTOS.h"`, `"task.h"`, and `"semphr.h"` in `main_cm4_freertos.c` because `FreeRTOS-Kernel/` is excluded by `.gitignore`. This is expected and resolves automatically after the first run.
* **Windows vs. Linux/macOS:** All core C firmware, C++ model, Python scripts, and ARM FreeRTOS QEMU runs are cross-platform. `main_rtos_host.c` uses `<windows.h>` threads for the PC burst-stall stress test and is automatically skipped on non-Windows OSes (where QEMU FreeRTOS still verifies 3-task preemption and stall immunity).
* **Tool auto-discovery on Windows:** `run_qemu_freertos.py` checks `PATH` first and then automatically searches `C:\Program Files` and `C:\Program Files (x86)` for `arm-none-eabi-gcc` and `qemu-system-arm`.

---

## 3. Judge Evaluation Guide: Testing Custom / Hidden `.bin` Streams

Both the pure-C firmware (`hemopulse_fw`) and C++ behavioural model (`hemopulse_model`) accept any raw dual-channel `.bin` stream directly from the command line (`[PDF, Sec 5, 11]`). Neither executable ever reads `*_gt.csv` or `dataset_manifest.json`.

### Required Input Binary Format (`[PDF, Sec 5]`)
* **Layout:** Raw binary file of interleaved little-endian `uint16_t` pairs (`[ch1_0, ch2_0, ch1_1, ch2_1, ...]`, `4` bytes per sample pair `[Assumed]`).
* **Resolution:** `12-bit` unsigned ADC values (`0..4095`) packed inside `16-bit` unsigned containers (`[PDF, Sec 5]`).
* **Sampling Rate:** `5 MSPS` per channel (`0.2 µs` per sample pair `[PDF, Sec 1, 3, 5]`).
* **Channels:** Channel 1 = Impedance (height proportional to volume); Channel 2 = Forward-scatter / Optical (`[PDF, Sec 5]`).

### A. Running on a Hidden Stream (PC Host Build)
First run `python final_demo.py` (or `python test_bench.py`) once to compile the executables, then feed any hidden `.bin` file:

**On Windows (PowerShell):**
```powershell
.\hemopulse_fw.exe <path\to\hidden.bin> events.csv uart.txt [k_cal_q16]
.\hemopulse_model.exe <path\to\hidden.bin> model_events.csv [k_cal_q16]
```
*(Real example on Windows: `.\hemopulse_fw.exe dataset\normal_medN.bin events.csv uart.txt`)*

**On Linux / macOS:**
```bash
./hemopulse_fw <path/to/hidden.bin> events.csv uart.txt [k_cal_q16]
./hemopulse_model <path/to/hidden.bin> model_events.csv [k_cal_q16]
```

* **Optional calibration argument (`[k_cal_q16]`):** Integer `Q16.16` gain factor (`counts/fL * 65536`). If omitted, it defaults to `884736` (`13.5` counts/fL `[Assumed]`).
  * **Gain-independent without `k_cal_q16`:** Peak detection, cell classification (`RBC`, `PLT`, `COINCIDENT`, `OFF_AXIS`, `UNKNOWN`), early clog detection, bubble detection, coincidence loss (`closs`), baseline drift (`DRIFT`), channel faults, and `RDW` all adapt automatically without knowing the stream's ADC gain.
  * **Gain-dependent:** Absolute `MCV` and `MPV` in femtolitres (`fL`)—and therefore `MICRO`/`MACRO` flags—scale linearly with `k_cal_q16` and require calibration when hardware gain changes (`[PDF, Sec 10]`).

### B. Running a Hidden Stream on ARM Cortex-M4 + FreeRTOS QEMU
`main_cm4_freertos.c` embeds its input stream into a separate `.adc_rom` section (`0 B` SRAM `[Assumed]`) via:
```c
.incbin "dataset/compound_high_clog.bin"
```
To test any custom `.bin` inside ARM Cortex-M4 QEMU, replace that path in `main_cm4_freertos.c` and run:
```bash
python run_qemu_freertos.py
```

---

## 4. Complete Output & Telemetry Field Reference

### A. UART0 / `uart.txt` Frame Format (`[PDF, Sec 3]`)
Every telemetry line uses the ASCII framing format:
```text
$HP,<seq>,<TYPE>,<payload>*<CRC16>
```
* **`<seq>`:** 4-digit incrementing frame sequence number (`0001`, `0002`, ... `[Assumed]`).
* **`<CRC16>`:** 4-character uppercase hex **CRC-16/CCITT** checksum (polynomial `0x1021`, init `0xFFFF` `[Assumed]`) computed over the ASCII string between `$` and `*` (i.e., `HP,<seq>,<TYPE>,<payload>`).

#### Example Live QEMU UART0 Output (`compound_high_clog.bin`)
```text
$HP,0001,SUM,valid=1,ev=260,rbc=165,rbc_c=192,plt=44,coinc=24,off=21,unk=6,mcv100=9282,rdw100=1460,mpv100=1371,closs=14*A5ED
$HP,0002,FLG,mask=0x0038,flags=CLOG+BUBBLE+DILUTE,clog_us=14025*3324
$HP,0003,HRB,0:0:3:0:0:0:12:128:15:1:1:1:1:1:2:0*C1FE
$HP,0004,HPL,6:21:8:1:5:2:1:0*1912
```

#### Field-by-Field UART0 Decoder
| Frame | Key | Meaning & Units |
| --- | --- | --- |
| **`SUM`** | `valid` | `1` = Ch 1 healthy; `0` = Ch 1 hardware fault (all counts & indices suppressed to `0` `[PDF, Sec 4]`). |
| **`SUM`** | `ev` | Total isolated pulse events processed by Layer 2. |
| **`SUM`** | `rbc` / `rbc_c` | Raw RBC count / Poisson coincidence-corrected RBC count (`17`-entry `Q16.16` LUT `[Assumed]`, `[PDF, Sec 4, 7]`). |
| **`SUM`** | `plt` | Detected platelet count (including resolved giant platelets). |
| **`SUM`** | `coinc` | Detected coincident (overlapping) multi-cell events. |
| **`SUM`** | `off` | Detected off-axis (symmetric M-shaped twin-peak) events. |
| **`SUM`** | `unk` | Borderline or Ch 2-faulted overlap-zone events safely abstained as `UNKNOWN` (`[PDF, Sec 4, 7]`). |
| **`SUM`** | `mcv100` | Mean Corpuscular Volume (`MCV`) in `fL x 100` (integer, zero-float printing). Example: `9282` = `92.82 fL`. |
| **`SUM`** | `rdw100` | Red Cell Distribution Width (`RDW_cv`) in `% x 100`. Example: `1460` = `14.60%`. |
| **`SUM`** | `mpv100` | Mean Platelet Volume (`MPV`) in `fL x 100`. Example: `1371` = `13.71 fL`. |
| **`SUM`** | `closs` | **Coincidence dead-time loss (%)**: percentage of total run time the aperture was occupied (`1.4 * sum(AUC/H1) / total_time_us` `[Assumed]`). Drives both `rbc -> rbc_c` Poisson correction and the `DILUTE` flag (`>= 14%` `[Assumed]`). |
| **`FLG`** | `mask` | 16-bit hexadecimal bitmask of all active anomaly flags (see table below). |
| **`FLG`** | `flags` | Human-readable `+`-joined active flags (`OK` if `mask == 0x0000`). |
| **`FLG`** | `clog_us` | Timestamp (in `µs` from stream start) when progressive clog was first detected (`0` if no clog). |
| **`HRB`** | `b0:b1:...:b15` | Compressed RBC volume histogram: `16` buckets (`0..192 fL`, `12 fL/bucket` `[Assumed]`, rebinned 4:1 from internal `64` bins). |
| **`HPL`** | `b0:b1:...:b7` | Compressed PLT volume histogram: `8` buckets (`0..48 fL`, `6 fL/bucket` `[Assumed]`, rebinned 4:1 from internal `32` bins). |

### B. Anomaly Flag Bitmask Table (`mask` / `flags` `[PDF, Sec 4]`)
| Bit | Hex Mask | Name | Trigger Condition (`[Assumed]` thresholds) |
| --- | --- | --- | --- |
| `0` | `0x0001` | `MICRO` | Ch 1 healthy, `>= 20` clean RBCs, and `MCV < 78 fL` |
| `1` | `0x0002` | `MACRO` | Ch 1 healthy, `>= 20` clean RBCs, and `MCV > 102 fL` |
| `2` | `0x0004` | `HIGH_RDW` | Ch 1 healthy, `>= 20` clean RBCs, and `RDW > 21.5%` |
| `3` | `0x0008` | `CLOG` | Rolling `9`-pulse median `AUC/H` & `FWHM` both `>= 1.32x` start-of-run width + (`>= 20%` rate drop OR `6`-pulse streak) |
| `4` | `0x0010` | `BUBBLE` | Ch 1 ADC saturation (`>= 4093`) AND `AUC/H > 1.80x` start-of-run width |
| `5` | `0x0020` | `DILUTE` | Coincidence dead-time loss `closs >= 14%` (auto-dilution recommended `[PDF, Sec 4, 10]`) |
| `6` | `0x0040` | `CH1_FLT` | Ch 1 stuck at rail (`<= 2` or `>= 4093`) or flatlined for `>= 200` consecutive samples (`40 µs`); suppresses counts |
| `7` | `0x0080` | `CH2_FLT` | Ch 2 stuck at rail or flatlined for `>= 200` consecutive samples (`40 µs`); overlap zone falls back to `UNKNOWN` |
| `8` | `0x0100` | `DRIFT` | Ch 1 healthy and baseline min-to-max span `> 25%` of live RBC reference height (gain-independent, no raw ADC floor) |

### C. FreeRTOS Diagnostic Line (`FREERTOS_OK ...` in QEMU)
```text
FREERTOS_OK prio=3>2>1 ticks=19 dropped=0 max_q=6 hwm_free_B=872/788/700 heap_B=0
```
| Key | Meaning |
| --- | --- |
| `prio=3>2>1` | Verified live FreeRTOS task priorities: `Pulse_ISR_Task (3)` > `Classify_Task (2)` > `Telemetry_Task (1)` (`[PDF, Sec 3]`). |
| `ticks` | Elapsed FreeRTOS `1 ms` (`[Assumed]`) SysTick count proving hardware timer & scheduler ran inside QEMU. |
| `dropped` | Total pulses dropped by Layer 1 (`0` required `[PDF, Sec 3, 6]`). |
| `max_q` | Peak SPSC ring-buffer occupancy (out of `32` slots `[Assumed]`) during the deliberate `12`-half (`~614 µs`) Layer-2 stall. |
| `hwm_free_B` | Measured FreeRTOS stack **High-Water Mark** (unused free bytes remaining `[PDF, Sec 10]`) for L1 / L2 / L3 tasks. |
| `heap_B=0` | Confirms `100%` static allocation (`0` bytes dynamic heap `[PDF, Sec 6, 10]`). |

### D. Per-Pulse CSV Output Files (`events.csv` & `model_events.csv`)
* **`events.csv` (from `hemopulse_fw`):**
  * `start_sample`, `end_sample`, `center_sample`: Pulse sample indices at `5 MSPS` (`divide by 5` for `µs`).
  * `base1_q16`, `base2_q16`: Captured Ch 1 and Ch 2 baselines in `Q16.16` (`divide by 65536` for ADC counts).
  * `h1_q16`, `width_us_q16`, `eff_w_us_q16`, `opt_ratio_q16`, `vol_fl_q16`: Extracted `Q16.16` features (`H1` counts, raw width `µs`, effective width `AUC/H1` `µs`, `H2/H1` optical ratio, volume `fL`).
  * `class`: Adaptive Layer-2 decision (`RBC`, `PLT`, `COINCIDENT`, `OFF_AXIS`, `UNKNOWN`).
  * `baseline_class`: Simple fixed-threshold classical baseline (`H1 < 380` -> `PLT`, else `RBC` `[Assumed]`) for comparison (`[PDF, Sec 9]`).
  * `confidence`: Decision confidence (`0..96%` `[Assumed]`; `<= 40%` for `UNKNOWN`, `0%` on `CH1_FAULT`).
  * `driver`: Exact rule that decided the pulse (e.g., `H1_REL_RBC`, `TWIN_SYM_VALLEY`, `R_AUC_H+R_FWHM`, `OVERLAP_CH2_LOW`, `OVERLAP_AMBIGUOUS`, `CH1_FAULT` `[PDF, Sec 2]`).
* **`model_events.csv` (from `hemopulse_model`):**
  * `center_sample`, `class`, `confidence`: Verified for `100.00%` match against `events.csv` (`[PDF, Sec 5, 7]`).
  * `cycles`: Estimated `80 MHz` ARM Cortex-M4 (`-O2` Thumb-2) CPU cycles for that pulse (`divide by 80` for `µs`).

### E. Console Summary Lines (`main_host.c` & `main_rtos_host.c`)
* **`SUMMARY ...` (`hemopulse_fw` stdout):** Prints total counts, `mcv_q16`/`rdw_q16`/`mpv_q16`, `coinc_loss_pct`, `dropped`, `max_q`, `flags`, `clog_us`, `uart_frames`, and `ram_bytes` (core static C SRAM).
* **`RTOS_STALL ...` (`hemopulse_rtos` stdout):** Prints `events`, `dropped`, `max_q`, `stall_halves`, `flags`, and `uart_frames` for the Windows 3-thread `20k` burst stall test.

---

## 5. Repository Structure & File-by-File Map (16 Clean Source Files)

### A. Core C Firmware (Pure Fixed-Point `Q16.16`, Zero `float`/`double` `[PDF, Sec 5, 6, 11]`)
| File | Role |
| --- | --- |
| `hemopulse_shared.h` | Shared `Q16.16` macros, static buffer sizes, `IsolatedPulse` / `PulseRingBuffer` / `RunSummary` structs, flag bitmasks, and public Layer 1–3 APIs. |
| `layer1_detector.c` | **Layer 1 (`Pulse_ISR_Task`, Highest Priority `[PDF, Sec 3]`):** 2x256-pair DMA double buffers (`[Assumed]`), 8-tap shift-only filter, idle baseline + `MAD` noise tracking, `7x/3x MAD` hysteresis, `4:1` shift binning (`48` bins = `38.4 µs`), `1024`-sample DC-step timeout, rail/flatline fault detection, and barrier-guarded lock-free 32-slot SPSC ring buffer. Zero classifier logic (`[PDF, Sec 3, 6]`). |
| `layer2_classifier.c` | **Layer 2 (`Classify_Task`, Medium Priority `[PDF, Sec 3]`):** Fused 2-pass `Q16.16` feature extraction (`H1`, `H2`, `Width`, `FWHM`, `AUC/H`, `Ch2/Ch1`), division-free `SMULL` classifier (`RBC`, `PLT`, `COINCIDENT`, `OFF_AXIS`, `UNKNOWN`) with confidence & driver, `64`/`32`-bin histograms, `MCV`/`RDW`/`MPV`, and `17`-entry `Q16.16` Poisson coincidence-correction LUT (`[Assumed]`). |
| `layer3_telemetry.c` | **Layer 3 (`Telemetry_Task`, Lowest Priority `[PDF, Sec 3]`):** Evaluates single & compound anomaly flags, suppresses counts on Ch 1 fault (`[PDF, Sec 4]`), and emits sequence-numbered **CRC-16/CCITT** UART frames (`[PDF, Sec 3]`). |

### B. RTOS & Target Harness
| File | Role |
| --- | --- |
| `FreeRTOSConfig.h` | FreeRTOS configuration enforcing `100%` static allocation (`0 B` heap `[PDF, Sec 6, 10]`), stack-overflow checks, `1 ms` tick (`[Assumed]`), and Cortex-M4 handlers. |
| `mps2_an386.ld` | ARM Cortex-M4 linker script enforcing the hard `< 32 KB` SRAM cap (`[PDF, Sec 6]`) and placing embedded ADC test data in `.adc_rom` (`0 B` SRAM `[Assumed]`). |
| `main_cm4_freertos.c` | Bare-metal ARM Cortex-M4 + FreeRTOS target runner for QEMU `mps2-an386` (`[PDF, Sec 5]`). Enforces `L1 > L2 > L3` priorities (`[PDF, Sec 3]`), injects a `12`-half (`~614 µs` `[Assumed]`) Layer-2 stall to prove `0` drops, outputs UART0 CRC-16 frames, and reports stack high-water marks (`[PDF, Sec 10]`). |
| `main_host.c` | Single-threaded PC CLI runner (`hemopulse_fw`) for fast batch verification across all streams and custom `.bin` files. |
| `main_rtos_host.c` | Windows 3-thread priority-preemptive runner (`hemopulse_rtos`) for stress-testing `>= 20,000` events/s bursts (`[PDF, Sec 6]`) under deliberate Layer-2/Layer-3 stalls. |

### C. C++ Behavioural Model
| File | Role |
| --- | --- |
| `hemopulse_model.cpp` | Standalone bit-exact C++ model (`HemoPulseModel`) mirroring Layers 1–3 with a documented `80 MHz` Cortex-M4 cycle-cost estimator (`[PDF, Sec 5, 6]`). |

### D. Python Generator, Verification & QEMU Runners
| File | Role |
| --- | --- |
| `pulse_generator.py` | Synthetic `5 MSPS` dual-channel pulse generator and 29-stream dataset builder (`dataset/` + `dataset_manifest.json` `[PDF, Sec 5, 11]`). |
| `test_bench.py` | Automated zero-float audit, C/C++ equivalence suite, latency/SRAM check, and Windows 20k burst RTOS stall test. |
| `run_qemu_freertos.py` | Auto-fetches FreeRTOS `V11.1.0`, cross-compiles ARM ELF, audits zero soft-float/FPU, checks Flash/SRAM, boots QEMU, and verifies CRC-16 + Host parity. |
| `final_demo.py` | One-command master verification & live ARM Cortex-M4 FreeRTOS QEMU demo; saves consolidated metrics to `final_report_metrics.txt`. |

### E. Repository Config & Documentation
| File | Role |
| --- | --- |
| `README.md` | This rulebook and evaluation guide. |
| `.gitignore` | Keeps compiled binaries, `dataset/`, `test_results/`, `FreeRTOS-Kernel/`, and Python caches out of version control. |

---

## 6. Architecture & Unknown-Input (Domain-Shift) Robustness

To survive hidden judge generators with unknown gain, baseline offset, drift, noise, pulse width, or optical polarity (`[PDF, Sec 7, 11]`), every detector and classifier rule is **relative and self-adapting**:
* **Noise-Adaptive Hysteresis:** Idle baseline and `MAD` noise floor update only *between* pulses; trigger thresholds scale automatically to `7x / 3x MAD` (`[Assumed]`).
* **DC-Step Recovery:** Any pulse stuck high for `1,024` samples (`204.8 µs` `[Assumed]`) force-closes and re-anchors the baseline so tracking never stalls.
* **Doublet-Safe Warmup:** Live RBC reference height (`h_rbc_ref`) initializes from an `8`-pulse upper-quartile order statistic (`[Assumed]`) gated by width so an early stacked doublet cannot lock the reference `2x` too high.
* **Dual Width Tracking (Coincidence vs. Clog):** Single-pulse coincidence and symmetric M-shape off-axis checks normalize `AUC/H` and `FWHM` against a rolling `9`-pulse single-cell median (`[Assumed]`), while progressive clogs compare that rolling median against start-of-run width plus a `16`-pulse rate drop (`[Assumed]`, `[PDF, Sec 4]`).
* **Gain- & Polarity-Agnostic Overlap Zone:** Giant PLTs vs. RBC fragments use live `Ch2/Ch1` cluster ratios (`>= 12.5%` relative separation guard `[Assumed]`) with no hardcoded ratio clamps—abstaining safely as `UNKNOWN` (`confidence <= 40%`) if Ch 2 is faulted or borderline (`[PDF, Sec 4, 7]`).
* **Gain-Independent Drift & Dead-Time:** `DRIFT` checks `base1_span > 25%` of live `h_rbc_ref` (`[Assumed]`) with no raw ADC floor, and `closs` uses time-occupancy (`AUC/H1` cancels gain).

---

## 7. Specifications (`[PDF]`) vs. Engineering Assumptions (`[Assumed]`)

| Parameter | Source Label | Value / Constraint |
| --- | --- | --- |
| Sampling rate & ADC container | `[PDF, Sec 1, 3, 5]` | `5 MSPS` per channel; `12-bit` in `16-bit` container (Ch 1 impedance, Ch 2 optical) |
| Normal cell volume ranges | `[PDF, Sec 1]` | RBC: `80–100 fL`; PLT: `2–20 fL` |
| Task priority hierarchy | `[PDF, Sec 3]` | `Pulse_ISR_Task` (L1) > `Classify_Task` (L2) > `Telemetry_Task` (L3); zero classifier in L1 |
| Numeric, memory & timing limits | `[PDF, Sec 5, 6, 11]` | Pure C, zero float/FPU, `Q16.16`; `< 32 KB` SRAM; `<= 15 µs` (`~1,200` cyc @ `80 MHz`); `0` drops (`10k` sust., `>= 20k` `100 ms` burst) |
| RTOS & buffering parameters | `[Assumed]` | FreeRTOS `V11.1.0`; `2 x 256`-pair DMA halves; `32`-slot SPSC queue; `4:1` shift binning (`48` bins = `38.4 µs`); `1024`-sample timeout |
| Adaptive thresholds & windows | `[Assumed]` | `7x / 3x MAD` hysteresis; `200`-sample fault streak; `8`-pulse warmup; `9`-pulse median width; `16`-pulse rate window; `17`-entry Poisson LUT |
| Default generator & flag thresholds | `[Assumed]` | `k_cal = 13.5` counts/fL (`884736` Q16.16); `sigma_t = 2.8 µs`; `MCV < 78 / > 102 fL`; `RDW > 21.5%`; `DILUTE >= 14%`; noise `sigma = 4.5 / 9.0 / 18.0` |
| Cycle-cost model (`80 MHz` M4) | `[Assumed]` | `5` cyc/bin Pass 1, `8` cyc/bin fused Pass 2, `28` cyc/Q16 div, `75` cyc `SMULL` tree + histograms |

---

## 8. Verified Scorecard (`python final_demo.py`)

| Verification Metric | Measured Result |
| --- | --- |
| **Zero-Float Binary Audit** | `0` float/double keywords (7 C files); `0` soft-float & `0` FPU instructions in ARM + FreeRTOS ELF (`[PDF, Sec 5, 6, 11]`) |
| **ARM Cortex-M4 + FreeRTOS Footprint** | **Flash:** `17.44 KB` (`17,860 B`) · **SRAM:** `16.74 KB` (`17,140 B` < `32 KB` `[PDF, Sec 6]`; core C `10.84 KB`) · **Heap:** `0 B` (`[PDF, Sec 10]`) |
| **FreeRTOS Priorities & Stack HWM** | `prio=3>2>1` (`[PDF, Sec 3]`) · `ticks=19` · free stack `872 B / 788 B / 700 B` (`[PDF, Sec 10]`) |
| **L2 Latency & CPU Load (`80 MHz` Model)** | **Avg:** `6.07 µs` (`486` cyc) · **Peak:** `10.15 µs` (`812` cyc <= `15 µs` `[PDF, Sec 6]`) · **L2 Load:** `6.07%` @ 10k/s, `12.14%` @ 20k/s |
| **Throughput & Stall Immunity** | `0` dropped pulses across `7,116` events (`max_q=6/32` QEMU `614 µs` stall; `max_q=13/32` 20k burst `768 µs` stall `[PDF, Sec 3, 6]`) |
| **C vs. C++ & Target Parity** | `7,116/7,116` (`100.00%`) C/C++ match, `0` flag mismatches (`[PDF, Sec 5, 7]`) · QEMU == Host UART0 `100%` |
| **Accuracy vs. Classical Baseline** | **Adaptive `Q16.16`:** `86.5%` vs. **Fixed Baseline:** `79.3%` (`+7.2%` `[PDF, Sec 9]`) · **Blind Domain-Shift:** `88.9%` (`[PDF, Sec 7]`) |
| **Faults, Drift & UART CRC-16** | `CH1_FLT` + count suppression `PASS` · Severe `DRIFT` `PASS` · `116/116` CRC-16 valid · QEMU compound `CLOG+BUBBLE+DILUTE` (`clog_us=14025`) |
| **`Q16.16` vs. `float64` Error Budget** | `H1 2.39%` · `W 0.000 µs` · `E 0.172 µs` · `Opt 0.0140` · `Vol 0.96 fL` · `MCV 0.96 fL` · `RDW 0.11%` · `MPV 0.87 fL` |

---

## 9. Implementation & Deployment Notes

* **Why `domain_shift_unknown` flags `MICRO` in blind mode:** The `domain_shift_unknown` stream intentionally lowers true Ch 1 gain to `9.0` counts/fL while the blind test bench passes the default `13.5` counts/fL (`[Assumed]`). Classification (`88.9%`) and `RDW` remain accurate without knowing gain, while uncalibrated `MCV` reads ~`33%` lower (`< 78 fL` -> `MICRO`) until `k_cal_q16` is updated via reference-bead calibration (`[PDF, Sec 10]`).
* **Hardware scaling for full-rate `5 MSPS` front-end filtering:** On an `80 MHz` Cortex-M4 (`16` cycles/sample pair `[Assumed]`), Layer 2 uses only `6.07%` CPU (`12.14%` burst), whereas real-hardware `5 MSPS` continuous front-end filtering would pair this firmware with hardware comparator/DMA pre-gating or a `480 MHz` Cortex-M7 (`[PDF, Sec 5]`).