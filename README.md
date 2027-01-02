# HemoPulse — Real-Time Fixed-Point Impedance & Optical Pulse Analysis

Pure-C bare-metal firmware with **FreeRTOS** (ARM Cortex-M4 on QEMU `mps2-an386`) and a bit-exact **C++ behavioural model** for dual-channel 5 MSPS RBC/platelet pulse isolation, classification, and anomaly detection.

> **Disclaimer:** Academic embedded-systems prototype only; no clinical or diagnostic claims are made.

## Architecture (Mandatory Priority Hierarchy)
1. **`Pulse_ISR_Task` (Priority 3 — `layer1_detector.c`):** 2×256-pair DMA double buffers, 8-tap shift-only filter, adaptive idle baseline + MAD noise floor, `7×/3× MAD` hysteresis, `4:1` shift binning (`48` bins = `38.4 µs`), `1024`-sample stuck-pulse timeout, rail/flatline fault detection, and barrier-guarded lock-free 32-slot SPSC ring buffer. Zero classifier logic in Layer 1.
2. **`Classify_Task` (Priority 2 — `layer2_classifier.c`):** Fused 2-pass `Q16.16` feature extraction (`H1`, `H2`, `Width`, `FWHM`, `AUC/H`, `Ch2/Ch1`) and division-free `SMULL` classifier (`RBC`, `PLT`, `COINCIDENT`, `OFF_AXIS`, `UNKNOWN`) with confidence scores, `64`/`32`-bin histograms, `MCV`/`RDW`/`MPV`, and a `17`-entry `Q16.16` Poisson coincidence-correction LUT.
3. **`Telemetry_Task` (Priority 1 — `layer3_telemetry.c`):** Single and compound anomaly flags (`MICRO`, `MACRO`, `HIGH_RDW`, `CLOG`, `BUBBLE`, `DILUTE`, `CH1_FLT`, `CH2_FLT`, `DRIFT`), failed-channel count suppression, and sequence-numbered **CRC-16/CCITT** UART0 telemetry.

## Verified Scorecard
| Metric | Measured Result |
| --- | --- |
| **Zero-Float Binary Audit** | `0` float/double keywords (7 C files); `0` soft-float & `0` FPU ops in ARM + FreeRTOS ELF |
| **ARM Cortex-M4 + FreeRTOS Footprint** | `17.44 KB` Flash (`17,860 B`) · `16.74 KB` SRAM (`17,140 B` < `32 KB`) · `0 B` heap |
| **FreeRTOS Priorities & Stack HWM** | `prio=3>2>1` · free stack `872 B / 788 B / 700 B` |
| **L2 Latency & CPU Load (80 MHz Model)** | Avg `6.07 µs` (`486` cyc) · Peak `10.15 µs` (`812` cyc ≤ `15 µs`) · `6.07%` @ 10k/s, `12.14%` @ 20k/s |
| **Throughput & Stall Immunity** | `0` dropped pulses across `7,116` events (`max_q=6/32` QEMU stall; `max_q=13/32` 20k burst stall) |
| **C vs. C++ & Target Parity** | `7,116/7,116` (`100.00%`) C/C++ match, `0` flag mismatches · QEMU == Host UART0 `100%` |
| **Accuracy vs. Classical Baseline** | `86.5%` adaptive vs. `79.3%` baseline (`+7.2%`) · `88.9%` blind uncalibrated domain-shift |
| **Faults, Drift & UART CRC-16** | `CH1_FLT` + count suppression `PASS` · `DRIFT` `PASS` · `116/116` CRC-16 frames valid |
| **Q16.16 vs. `float64` Error Budget** | `MCV 0.96 fL` · `RDW 0.11%` · `MPV 0.87 fL` · `Width 0.000 µs` · `AUC/H 0.172 µs` |

## Repository Structure
```text
.
├── hemopulse_shared.h      # Shared Q16.16 types, SPSC ring buffer & layer APIs
├── layer1_detector.c       # Layer 1: DMA capture, adaptive hysteresis, 4:1 binning, fault detection
├── layer2_classifier.c     # Layer 2: Fused Q16.16 features, division-free classifier, histograms, LUT
├── layer3_telemetry.c      # Layer 3: Compound anomaly flags & CRC-16/CCITT UART framing
├── FreeRTOSConfig.h        # 100% static FreeRTOS configuration (zero heap, stack overflow checks)
├── main_cm4_freertos.c     # ARM Cortex-M4 FreeRTOS firmware + preemptive stall test (QEMU mps2-an386)
├── mps2_an386.ld           # Cortex-M4 linker script enforcing the 32 KB SRAM limit
├── main_host.c             # Single-threaded host verification runner
├── main_rtos_host.c        # Windows 3-task priority-preemptive burst-stall runner
├── hemopulse_model.cpp     # Bit-exact C++ behavioural model + 80 MHz Cortex-M4 cycle estimator
├── pulse_generator.py      # Synthetic 5 MSPS dual-channel generator & 29-stream dataset builder
├── test_bench.py           # Zero-float audit, C/C++ equivalence & host RTOS burst-stall suite
├── run_qemu_freertos.py    # Auto-fetches FreeRTOS V11.1.0, cross-compiles ELF, audits & boots QEMU
└── final_demo.py           # One-command full verification suite & live ARM FreeRTOS QEMU demo