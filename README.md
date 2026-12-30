# HemoPulse — Real-Time Fixed-Point Impedance & Optical Pulse Analysis

Pure-C bare-metal firmware with FreeRTOS (ARM Cortex-M4 on QEMU `mps2-an386`) and an equivalent C++ behavioural model for dual-channel 5 MSPS RBC/platelet pulse classification and anomaly detection.

> **Disclaimer:** Academic embedded-systems prototype only; no clinical or diagnostic claims are made.

## Architecture
- **Layer 1 (`layer1_detector.c`) — `Pulse_ISR_Task` (Highest Priority):** Dual-channel DMA double buffering, 8-tap shift-only filter, adaptive `Q16.16` baseline + idle MAD noise tracking, self-scaling hysteresis isolation, channel-fault detection, lock-free SPSC ring buffer.
- **Layer 2 (`layer2_classifier.c`) — `Classify_Task` (Medium Priority):** Fused `Q16.16` feature extraction (height, width, FWHM, `AUC/H`, `Ch2/Ch1`), division-free classifier (`RBC`, `PLT`, `COINCIDENT`, `OFF_AXIS`, `UNKNOWN`), histograms, MCV/RDW/MPV, and fixed-point Poisson coincidence LUT.
- **Layer 3 (`layer3_telemetry.c`) — `Telemetry_Task` (Lowest Priority):** Single and compound anomaly flags (`MICRO`, `MACRO`, `HIGH_RDW`, `CLOG`, `BUBBLE`, `DILUTE`, `CH1_FLT`, `CH2_FLT`, `DRIFT`) over CRC-16/CCITT simulated UART frames.
- **Behavioural Model (`hemopulse_model.cpp`):** Bit-exact C++ model with an 80 MHz ARM Cortex-M4 cycle-cost estimator.

## Quick Start
Run the full pipeline (dataset generation, zero-float audit, C/C++ equivalence, host RTOS burst-stall test, and live ARM Cortex-M4 FreeRTOS QEMU demo):

```bash
python final_demo.py