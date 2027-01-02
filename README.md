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
1. Generates all **29** synthetic test streams (`[Assumed]`, exceeding `≥ 6` conditions × `≥ 3` noise levels `[PDF, Sec 9]`) in `dataset/`.
2. Audits all **7** C firmware files for **zero `float`/`double` keywords** (`[PDF, Sec 5, 6, 11]`).
3. Compiles the host C firmware, C++ behavioural model, and (on Windows) the 3-task host RTOS runner.
4. Runs all 29 streams **100% blindly** (no peeking at `dataset_manifest.json` or `*_gt.csv`) and verifies `100.00%` C-vs-C++ equivalence (`[PDF, Sec 5, 7]`), `100%` UART CRC-16 validity (`[PDF, Sec 3]`), `CH1_FLT` count suppression (`[PDF, Sec 4]`), severe `DRIFT` detection, blind domain-shift accuracy (`[PDF, Sec 7]`), and the `Q16.16` vs. `float64` error budget (`[PDF, Sec 7]`).
5. Auto-downloads **FreeRTOS-Kernel `V11.1.0`** (`[Assumed]`) once, cross-compiles the ARM Cortex-M4 `.elf`, audits it for **zero soft-float symbols & zero FPU instructions** (`[PDF, Sec 5, 6, 11]`), verifies `< 32 KB` SRAM (`[PDF, Sec 6]`), boots **QEMU (`mps2-an386`)** (`[PDF, Sec 5]`), and confirms `100%` UART0 parity with the host build.

Individual verification scripts can also be run directly:
```bash
python test_bench.py          # Zero-float audit, C/C++ equivalence & 20k burst RTOS stall test
python run_qemu_freertos.py   # ARM Cortex-M4 + FreeRTOS ELF audit & live QEMU UART0 demo
```

---

## 2. Judge Evaluation Guide: Testing Custom / Hidden `.bin` Streams

Both the pure-C firmware (`hemopulse_fw`) and C++ behavioural model (`hemopulse_model`) accept any raw dual-channel `.bin` stream directly from the command line (`[PDF, Sec 5, 11]`).

### Required Input Binary Format (`[PDF, Sec 5]`)
* **Layout:** Raw binary file of interleaved little-endian `uint16_t` pairs (`[ch1_0, ch2_0, ch1_1, ch2_1, ...]`, `4` bytes per sample pair `[Assumed]`).
* **Resolution:** `12-bit` ADC values (`0..4095`) packed inside `16-bit` unsigned containers (`[PDF, Sec 5]`).
* **Sampling Rate:** `5 MSPS` per channel (`[PDF, Sec 1, 3, 5]`).
* **Channels:** Channel 1 = Impedance (height $\propto$ volume); Channel 2 = Forward-scatter / Optical (`[PDF, Sec 5]`).

### Running on a Hidden Stream (PC Host Build)
First run `python final_demo.py` (or `python test_bench.py`) once to compile the executables, then feed any hidden `.bin` file:

**On Windows (PowerShell):**
```powershell
.\hemopulse_fw.exe <path\to\hidden.bin> events.csv uart.txt
.\hemopulse_model.exe <path\to\hidden.bin> model_events.csv
```

**On Linux / macOS:**
```bash
./hemopulse_fw <path/to/hidden.bin> events.csv uart.txt
./hemopulse_model <path/to/hidden.bin> model_events.csv
```

*(Example using a generated stream on Windows: `.\hemopulse_fw.exe dataset\normal_medN.bin events.csv uart.txt`)*

* **Optional 4th argument (`[k_cal_q16]`):** Both executables accept an optional integer `Q16.16` calibration factor (`counts/fL × 65536`) as the final argument (defaults to `884736` = `13.5` counts/fL `[Assumed]`). Cell classification, coincidence/off-axis/clog/drift detection, and `RDW` are **gain-independent**; absolute `MCV`/`MPV` in `fL` scale with `k_cal_q16` (`[PDF, Sec 10]`).

### Running a Hidden Stream on ARM Cortex-M4 + FreeRTOS QEMU
`main_cm4_freertos.c` embeds its input stream into a separate `.adc_rom` section (`0 B` SRAM `[Assumed]`) via `.incbin "dataset/compound_high_clog.bin"`. To test a custom `.bin` inside QEMU, replace that path in `main_cm4_freertos.c` and run `python run_qemu_freertos.py`.

### Output Files Explained
* **`events.csv` (C Firmware):** Per-pulse log (`start_sample`, `end_sample`, `center_sample`, baselines, `Q16.16` features, `class`, `baseline_class`, `confidence`, and `driver` feature `[PDF, Sec 2]`).
* **`uart.txt` (C Firmware):** Sequence-numbered **CRC-16/CCITT** (`[Assumed]`) UART frames (`$HP,seq,TYPE,body*CRC`) for Summary (`SUM`), Flags (`FLG`), RBC Histogram (`HRB`), and PLT Histogram (`HPL`) (`[PDF, Sec 3]`).
* **`model_events.csv` (C++ Model):** Per-pulse `center_sample`, `class`, `confidence`, and estimated `80 MHz` (`[PDF, Sec 6]`) Cortex-M4 cycles for bit-exact C-vs-C++ equivalence checking (`[PDF, Sec 5, 7]`).

---

## 3. Prerequisites & Important Notes Before Running

| Tool | Purpose | Required? |
| --- | --- | --- |
| **Python 3.10+** + **`numpy`** | Synthetic generator, test bench, error budget & QEMU runner | **Yes** |
| **`gcc`** & **`g++`** (C11 / C++17) | Builds host C firmware (`hemopulse_fw`), C++ model (`hemopulse_model`), and Windows RTOS runner | **Yes** |
| **`arm-none-eabi-gcc`** (GNU Arm Embedded Toolchain) | Cross-compiles bare-metal ARM Cortex-M4 + FreeRTOS `.elf` & runs binary float/size audits | **Yes** (for QEMU) |
| **`qemu-system-arm`** | Emulates ARM Cortex-M4 (`mps2-an386`) with real FreeRTOS & UART0 | **Yes** (for QEMU) |

### Good to Know Before You Run
* **First-time internet access:** `run_qemu_freertos.py` downloads official **FreeRTOS-Kernel `V11.1.0`** (`~3 MB` `[Assumed]`) into `FreeRTOS-Kernel/` once and caches it locally.
* **IDE red squiggles on FreeRTOS headers:** Before running `run_qemu_freertos.py`, editors like VS Code may underline `#include "FreeRTOS.h"`, `"task.h"`, and `"semphr.h"` in `main_cm4_freertos.c` because `FreeRTOS-Kernel/` is not committed to Git. This is expected and does not affect compilation.
* **Windows vs. Linux/macOS:** All core C firmware, C++ model, Python scripts, and ARM FreeRTOS QEMU runs are cross-platform. `main_rtos_host.c` uses `<windows.h>` threads for the PC burst-stall stress test and is automatically skipped on non-Windows OSes (where QEMU FreeRTOS still verifies RTOS preemption).

---

## 4. Repository Structure & File-by-File Map (16 Source Files)

### A. Core C Firmware (Pure Fixed-Point `Q16.16`, Zero `float`/`double` `[PDF, Sec 5, 6, 11]`)
| File | Role |
| --- | --- |
| `hemopulse_shared.h` | Shared `Q16.16` macros, static buffer sizes, `IsolatedPulse` / `PulseRingBuffer` / `RunSummary` structs, flag bitmasks, and public Layer 1–3 APIs. |
| `layer1_detector.c` | **Layer 1 (`Pulse_ISR_Task`, Highest Priority `[PDF, Sec 3]`):** 2×256-pair DMA double buffers (`[Assumed]`), 8-tap shift-only filter, idle baseline + `MAD` noise tracking, `7×/3× MAD` hysteresis, `4:1` shift binning (`48` bins = `38.4 µs`), `1024`-sample stuck-pulse timeout, rail/flatline fault detection, and barrier-guarded lock-free 32-slot SPSC ring buffer. Zero classifier logic (`[PDF, Sec 3, 6]`). |
| `layer2_classifier.c` | **Layer 2 (`Classify_Task`, Medium Priority `[PDF, Sec 3]`):** Fused 2-pass `Q16.16` feature extraction (`H1`, `H2`, `Width`, `FWHM`, `AUC/H`, `Ch2/Ch1`), division-free `SMULL` classifier (`RBC`, `PLT`, `COINCIDENT`, `OFF_AXIS`, `UNKNOWN`) with confidence & driver, `64`/`32`-bin histograms, `MCV`/`RDW`/`MPV`, and `17`-entry `Q16.16` Poisson coincidence-correction LUT (`[Assumed]`). |
| `layer3_telemetry.c` | **Layer 3 (`Telemetry_Task`, Lowest Priority `[PDF, Sec 3]`):** Evaluates single & compound anomaly flags (`MICRO`, `MACRO`, `HIGH_RDW`, `CLOG`, `BUBBLE`, `DILUTE`, `CH1_FLT`, `CH2_FLT`, `DRIFT` `[PDF, Sec 4]`), suppresses counts on Ch 1 fault (`[PDF, Sec 4]`), and emits sequence-numbered **CRC-16/CCITT** UART frames (`[PDF, Sec 3]`). |

### B. RTOS & Target Harness
| File | Role |
| --- | --- |
| `FreeRTOSConfig.h` | FreeRTOS configuration enforcing `100%` static allocation (`0 B` heap `[PDF, Sec 6, 10]`), stack-overflow checks, `1 ms` tick (`[Assumed]`), and Cortex-M4 handlers. |
| `mps2_an386.ld` | ARM Cortex-M4 linker script enforcing the hard `< 32 KB` SRAM cap (`[PDF, Sec 6]`) and placing embedded ADC test data in `.adc_rom` (`0 B` SRAM `[Assumed]`). |
| `main_cm4_freertos.c` | Bare-metal ARM Cortex-M4 + FreeRTOS target runner for QEMU `mps2-an386` (`[PDF, Sec 5]`). Enforces `L1 > L2 > L3` priorities (`[PDF, Sec 3]`), injects a `12`-half (`~614 µs` `[Assumed]`) Layer-2 stall to prove `0` drops, outputs UART0 CRC-16 frames, and reports stack high-water marks (`[PDF, Sec 10]`). |
| `main_host.c` | Single-threaded PC CLI runner (`hemopulse_fw`) for fast batch verification across all streams and custom `.bin` files. |
| `main_rtos_host.c` | Windows 3-thread priority-preemptive runner (`hemopulse_rtos`) for stress-testing `≥ 20,000` events/s bursts (`[PDF, Sec 6]`) under deliberate Layer-2/Layer-3 stalls. |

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

## 5. Architecture & Unknown-Input (Domain-Shift) Robustness

To survive hidden judge generators with unknown gain, baseline offset, drift, noise, pulse width, or optical polarity (`[PDF, Sec 7, 11]`), every detector and classifier rule is **relative and self-adapting**:

* **Noise-Adaptive Hysteresis:** Idle baseline and `MAD` noise floor update only *between* pulses; trigger thresholds scale automatically to `7× / 3× MAD` (`[Assumed]`).
* **DC-Step Recovery:** Any pulse stuck high for `1,024` samples (`204.8 µs` `[Assumed]`) force-closes and re-anchors the baseline so tracking never stalls.
* **Doublet-Safe Warmup:** Live RBC reference height (`h_rbc_ref`) initializes from an `8`-pulse upper-quartile order statistic (`[Assumed]`) gated by width so an early stacked doublet cannot lock the reference `2×` too high.
* **Dual Width Tracking (Coincidence vs. Clog):** Single-pulse coincidence and symmetric M-shape off-axis checks normalize `AUC/H` and `FWHM` against a rolling `9`-pulse single-cell median (`[Assumed]`), while progressive clogs compare that rolling median against start-of-run width plus a `16`-pulse rate drop (`[Assumed]`, `[PDF, Sec 4]`).
* **Gain- & Polarity-Agnostic Overlap Zone:** Giant PLTs vs. RBC fragments use live `Ch2/Ch1` cluster ratios (`≥ 12.5%` relative separation guard `[Assumed]`) with no hardcoded ratio clamps—abstaining safely as `UNKNOWN` (`confidence ≤ 40%`) if Ch 2 is faulted or borderline (`[PDF, Sec 4, 7]`).
* **Gain-Independent Drift:** `AFLAG_BASELINE_DRIFT` checks `base1_span > 25%` of live `h_rbc_ref` (`[Assumed]`) with no raw ADC count floor.

---

## 6. Specifications (`[PDF]`) vs. Engineering Assumptions (`[Assumed]`)

| Parameter | Source Label | Value / Constraint |
| --- | --- | --- |
| Sampling rate & ADC container | `[PDF, Sec 1, 3, 5]` | `5 MSPS` per channel; `12-bit` in `16-bit` container (Ch 1 impedance, Ch 2 optical) |
| Normal cell volume ranges | `[PDF, Sec 1]` | RBC: `80–100 fL`; PLT: `2–20 fL` |
| Task priority hierarchy | `[PDF, Sec 3]` | `Pulse_ISR_Task` (L1) > `Classify_Task` (L2) > `Telemetry_Task` (L3); zero classifier in L1 |
| Numeric, memory & timing limits | `[PDF, Sec 5, 6, 11]` | Pure C, zero float/FPU, `Q16.16`; `< 32 KB` SRAM; `≤ 15 µs` (`~1,200` cyc @ `80 MHz`); `0` drops (`10k` sust., `≥ 20k` `100 ms` burst) |
| RTOS & buffering parameters | `[Assumed]` | FreeRTOS `V11.1.0`; `2 × 256`-pair DMA halves; `32`-slot SPSC queue; `4:1` shift binning (`48` bins = `38.4 µs`); `1024`-sample timeout |
| Adaptive thresholds & windows | `[Assumed]` | `7× / 3× MAD` hysteresis; `200`-sample fault streak; `8`-pulse warmup; `9`-pulse median width; `16`-pulse rate window; `17`-entry Poisson LUT |
| Default generator & flag thresholds | `[Assumed]` | `k_cal = 13.5` counts/fL (`884736` Q16.16); `σ_t = 2.8 µs`; `MCV < 78 / > 102 fL`; `RDW > 21.5%`; `DILUTE ≥ 14%`; noise `σ = 4.5 / 9.0 / 18.0` |
| Cycle-cost model (`80 MHz` M4) | `[Assumed]` | `5` cyc/bin Pass 1, `8` cyc/bin fused Pass 2, `28` cyc/Q16 div, `75` cyc `SMULL` tree + histograms |

---

## 7. Verified Scorecard (`python final_demo.py`)

| Verification Metric | Measured Result |
| --- | --- |
| **Zero-Float Binary Audit** | `0` float/double keywords (7 C files); `0` soft-float & `0` FPU instructions in ARM + FreeRTOS ELF (`[PDF, Sec 5, 6, 11]`) |
| **ARM Cortex-M4 + FreeRTOS Footprint** | **Flash:** `17.44 KB` (`17,860 B`) · **SRAM:** `16.74 KB` (`17,140 B` < `32 KB` `[PDF, Sec 6]`; core C `10.84 KB`) · **Heap:** `0 B` (`[PDF, Sec 10]`) |
| **FreeRTOS Priorities & Stack HWM** | `prio=3>2>1` (`[PDF, Sec 3]`) · `ticks=19` · free stack `872 B / 788 B / 700 B` (`[PDF, Sec 10]`) |
| **L2 Latency & CPU Load (`80 MHz` Model)** | **Avg:** `6.07 µs` (`486` cyc) · **Peak:** `10.15 µs` (`812` cyc ≤ `15 µs` `[PDF, Sec 6]`) · **L2 Load:** `6.07%` @ 10k/s, `12.14%` @ 20k/s |
| **Throughput & Stall Immunity** | `0` dropped pulses across `7,116` events (`max_q=6/32` QEMU `614 µs` stall; `max_q=13/32` 20k burst `768 µs` stall `[PDF, Sec 3, 6]`) |
| **C vs. C++ & Target Parity** | `7,116/7,116` (`100.00%`) C/C++ match, `0` flag mismatches (`[PDF, Sec 5, 7]`) · QEMU == Host UART0 `100%` |
| **Accuracy vs. Classical Baseline** | **Adaptive `Q16.16`:** `86.5%` vs. **Fixed Baseline:** `79.3%` (`+7.2%` `[PDF, Sec 9]`) · **Blind Domain-Shift:** `88.9%` (`[PDF, Sec 7]`) |
| **Faults, Drift & UART CRC-16** | `CH1_FLT` + count suppression `PASS` · Severe `DRIFT` `PASS` · `116/116` CRC-16 valid · QEMU compound `CLOG+BUBBLE+DILUTE` (`clog_us=14025`) |
| **`Q16.16` vs. `float64` Error Budget** | `H1 2.39%` · `W 0.000 µs` · `E 0.172 µs` · `Opt 0.0140` · `Vol 0.96 fL` · `MCV 0.96 fL` · `RDW 0.11%` · `MPV 0.87 fL` |