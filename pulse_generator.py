import csv
import json
from pathlib import Path
import numpy as np

# ==============================================================================
# FIXED SPECIFICATIONS [PDF] & DEFAULT MODELING PARAMETERS [Assumed]
# ==============================================================================
FS_HZ = 5_000_000          # 5 MSPS per channel [PDF, Sec 1, 3, 5]
ADC_MAX = 4095             # 12-bit max value [PDF, Sec 5]
DATASET_VERSION = 2        # Triggers automatic dataset refresh [Assumed]

DEFAULT_PARAMS = {
    "k_cal_counts_per_fl": 13.5,   # Ch1 impedance gain (counts/fL) [Assumed]
    "baseline_nominal": 320.0,     # Nominal resting baseline [Assumed]
    "drift_amp": 45.0,             # Slow drift amplitude in counts [Assumed]
    "drift_freq_hz": 7.0,          # Slow drift frequency in Hz [Assumed]
    "sigma_time_us": 2.8,          # Normal single-cell Gaussian sigma [Assumed]
    "opt_ratio_rbc": 1.28,         # Ch2/Ch1 ratio for RBC & fragments [Assumed]
    "opt_ratio_plt": 0.62,         # Ch2/Ch1 ratio for PLT & giant PLT [Assumed]
    "opt_ratio_ambig": 0.95,       # Borderline overlap ratio [Assumed]
    "off_axis_prob": 0.05,         # Fraction of RBCs traveling off-axis [Assumed]
}


def _gaussian(t_us: np.ndarray, t0_us: float, amp: float, sigma_us: float) -> np.ndarray:
    return amp * np.exp(-0.5 * ((t_us - t0_us) / sigma_us) ** 2)


def _m_shaped(t_us: np.ndarray, t0_us: float, amp: float, sigma_us: float) -> np.ndarray:
    """Off-axis M-shaped twin-peaked pulse [PDF, Sec 4] [Assumed]."""
    offset = 1.3 * sigma_us        # Twin-peak half-spacing [Assumed]
    sub_sigma = 0.72 * sigma_us    # Sub-peak width [Assumed]
    p1 = 0.92 * amp * np.exp(-0.5 * ((t_us - (t0_us - offset)) / sub_sigma) ** 2)
    p2 = 0.96 * amp * np.exp(-0.5 * ((t_us - (t0_us + offset)) / sub_sigma) ** 2)
    return p1 + p2


def generate_stream(
    duration_s: float = 0.025,       # 25 ms default stream [Assumed]
    event_rate_hz: float = 10_000.0, # 10,000 events/s sustained [PDF, Sec 6]
    noise_std: float = 9.0,          # Medium noise level [Assumed]
    conditions: list | None = None,  # Composable list for compound tests [PDF, Sec 4]
    params: dict | None = None,      # Override for domain-shift tests [PDF, Sec 7]
    seed: int = 42,                  # Reproducible seed [Assumed]
):
    if conditions is None:
        conditions = ["normal"]
    cfg = dict(DEFAULT_PARAMS)
    if params:
        cfg.update(params)

    rng = np.random.default_rng(seed)
    n_samples = int(FS_HZ * duration_s)
    t_s = np.arange(n_samples, dtype=np.float64) / FS_HZ

    # Adjust event rate for concentration modes [PDF, Sec 4, 6, 9]
    base_rate = event_rate_hz
    if "high_count" in conditions:
        base_rate = 18_000.0         # High concentration [Assumed]
    elif "low_count" in conditions:
        base_rate = 2_500.0          # Low concentration [Assumed]

    # 1. Baseline + slow drift [PDF, Sec 4, 5] [Assumed]
    drift_amp = cfg["drift_amp"] * (4.2 if "severe_drift" in conditions else 1.0)
    drift = drift_amp * np.sin(2.0 * np.pi * cfg["drift_freq_hz"] * t_s)
    ch1 = np.full(n_samples, cfg["baseline_nominal"], dtype=np.float64) + drift
    ch2 = np.full(n_samples, cfg["baseline_nominal"], dtype=np.float64) + 0.8 * drift

    # 2. Generate non-homogeneous Poisson arrival times [Assumed]
    # Supports 100 ms burst at >= 20,000 events/s [PDF, Sec 6] and progressive clog [PDF, Sec 4]
    arrival_times_s = []
    t_curr = 0.0
    margin_s = 35e-6                 # Keep edges pulse-free [Assumed]
    half_s = duration_s * 0.5

    while t_curr < (duration_s - margin_s):
        local_rate = base_rate
        if "burst_20k" in conditions and (0.010 <= t_curr <= 0.110):
            local_rate = 22_000.0    # 100 ms burst >= 20,000 events/s [PDF, Sec 6] [Assumed]
        if "clogged_progressive" in conditions and t_curr >= half_s:
            local_rate *= 0.50       # 50% rate drop during clog [PDF, Sec 4] [Assumed]
        elif "clogged_static" in conditions:
            local_rate *= 0.50

        t_curr += rng.exponential(1.0 / max(local_rate, 100.0))
        if margin_s < t_curr < (duration_s - margin_s):
            arrival_times_s.append(t_curr)

    ground_truth = []
    sigma_base = cfg["sigma_time_us"]

    # 3. Synthesize each cell pulse [PDF, Sec 1, 4, 5]
    for idx, t0_s in enumerate(arrival_times_s):
        clog_active = ("clogged_static" in conditions) or (
            "clogged_progressive" in conditions and t0_s >= half_s
        )
        width_scale = 1.85 if clog_active else 1.0  # Pulse-width growth [PDF, Sec 4] [Assumed]
        sigma_us = sigma_base * width_scale * rng.normal(1.0, 0.05)

        coinc_win_s = 4.2 * sigma_us * 1e-6         # Coincidence proximity [Assumed]
        is_coincident = False
        if idx > 0 and (t0_s - arrival_times_s[idx - 1]) < coinc_win_s:
            is_coincident = True
        if idx + 1 < len(arrival_times_s) and (arrival_times_s[idx + 1] - t0_s) < coinc_win_s:
            is_coincident = True

        # Select cell class [Assumed proportions]
        u = rng.random()
        if u < 0.78:
            cell_class = "RBC"
            if "microcytic" in conditions:
                vol_fl = rng.normal(64.0, 6.0)      # Shifted left [PDF, Sec 4] [Assumed]
            elif "macrocytic" in conditions:
                vol_fl = rng.normal(116.0, 8.0)     # Shifted right [PDF, Sec 4] [Assumed]
            elif "high_anisocytosis" in conditions:
                vol_fl = rng.normal(90.0, 22.0)     # High RDW spread [PDF, Sec 4] [Assumed]
            else:
                vol_fl = rng.normal(90.0, 5.0)      # Normal RBC: 80-100 fL [PDF, Sec 1]
            vol_fl = float(np.clip(vol_fl, 42.0, 165.0))
            opt_ratio = rng.normal(cfg["opt_ratio_rbc"], 0.06)
        elif u < 0.93:
            cell_class = "PLT"
            vol_fl = float(np.clip(rng.normal(9.5, 3.2), 2.0, 20.0))  # 2-20 fL [PDF, Sec 1]
            opt_ratio = rng.normal(cfg["opt_ratio_plt"], 0.06)
        elif u < 0.96:
            cell_class = "GIANT_PLT"
            vol_fl = float(rng.uniform(22.0, 42.0)) # Overlap zone [PDF, Sec 4] [Assumed]
            opt_ratio = rng.normal(cfg["opt_ratio_plt"], 0.06)
        elif u < 0.985:
            cell_class = "RBC_FRAG"
            vol_fl = float(rng.uniform(22.0, 42.0)) # Overlap zone [PDF, Sec 4] [Assumed]
            opt_ratio = rng.normal(cfg["opt_ratio_rbc"], 0.06)
        else:
            cell_class = "AMBIGUOUS"
            vol_fl = float(rng.uniform(22.0, 42.0)) # Borderline for "unknown" [PDF, Sec 4, 7]
            opt_ratio = rng.normal(cfg["opt_ratio_ambig"], 0.04)

        is_off_axis = (cell_class == "RBC") and (rng.random() < cfg["off_axis_prob"])

        amp_ch1 = vol_fl * cfg["k_cal_counts_per_fl"]
        amp_ch2 = amp_ch1 * max(0.05, opt_ratio)

        half_win = int(6.0 * sigma_us * 1e-6 * FS_HZ)
        center_idx = int(t0_s * FS_HZ)
        s_start = max(0, center_idx - half_win)
        s_end = min(n_samples, center_idx + half_win)
        local_t_us = (np.arange(s_start, s_end) / FS_HZ) * 1e6
        t0_us = t0_s * 1e6

        if is_off_axis:
            p1 = _m_shaped(local_t_us, t0_us, amp_ch1, sigma_us)
            p2 = _m_shaped(local_t_us, t0_us, amp_ch2, sigma_us)
        else:
            p1 = _gaussian(local_t_us, t0_us, amp_ch1, sigma_us)
            p2 = _gaussian(local_t_us, t0_us, amp_ch2, sigma_us)

        ch1[s_start:s_end] += p1
        ch2[s_start:s_end] += p2

        ground_truth.append({
            "sample_idx": center_idx,
            "time_us": round(t0_us, 3),
            "class": cell_class,
            "volume_fl": round(vol_fl, 2),
            "is_coincident": int(is_coincident),
            "is_off_axis": int(is_off_axis),
            "is_clogged": int(clog_active),
        })

    # 4. Inject air-bubble artifact if clog/bubble active [PDF, Sec 4] [Assumed]
    if "clogged_progressive" in conditions or "bubble" in conditions:
        t_bub_s = duration_s * 0.75
        bub_sigma_us = 11.0                         # Wide bubble pulse [Assumed]
        center_idx = int(t_bub_s * FS_HZ)
        half_win = int(5.0 * bub_sigma_us * 1e-6 * FS_HZ)
        s_start = max(0, center_idx - half_win)
        s_end = min(n_samples, center_idx + half_win)
        local_t_us = (np.arange(s_start, s_end) / FS_HZ) * 1e6
        ch1[s_start:s_end] += _gaussian(local_t_us, t_bub_s * 1e6, 3900.0, bub_sigma_us)
        ch2[s_start:s_end] += _gaussian(local_t_us, t_bub_s * 1e6, 1200.0, bub_sigma_us)
        ground_truth.append({
            "sample_idx": center_idx,
            "time_us": round(t_bub_s * 1e6, 3),
            "class": "BUBBLE",
            "volume_fl": 0.0,
            "is_coincident": 0,
            "is_off_axis": 0,
            "is_clogged": 1,
        })
        ground_truth.sort(key=lambda r: r["sample_idx"])

    # 5. Add electronic noise [PDF, Sec 5]
    ch1 += rng.normal(0.0, noise_std, size=n_samples)
    ch2 += rng.normal(0.0, noise_std, size=n_samples)

    # 6. Inject ADC channel fault in second half [PDF, Sec 4, 7]
    if "ch2_rail_fault" in conditions:
        ch2[n_samples // 2 :] = ADC_MAX             # Ch2 stuck at 4095 rail [Assumed]
    elif "ch1_flatline_fault" in conditions:
        ch1[n_samples // 2 :] = cfg["baseline_nominal"]  # Ch1 dead/flatlined [Assumed]

    # Quantize to 12-bit inside 16-bit container [PDF, Sec 5]
    ch1_u16 = np.clip(np.round(ch1), 0, ADC_MAX).astype(np.uint16)
    ch2_u16 = np.clip(np.round(ch2), 0, ADC_MAX).astype(np.uint16)
    return ch1_u16, ch2_u16, ground_truth


def save_stream(ch1: np.ndarray, ch2: np.ndarray, gt: list, out_prefix: Path):
    interleaved = np.empty(ch1.size + ch2.size, dtype=np.uint16)
    interleaved[0::2] = ch1
    interleaved[1::2] = ch2
    interleaved.tofile(f"{out_prefix}.bin")

    with open(f"{out_prefix}_gt.csv", "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=gt[0].keys())
        writer.writeheader()
        writer.writerows(gt)


def build_days1_5_dataset(out_dir: str = "dataset"):
    """Generates >= 6 conditions x 3 noise levels + burst, compound, fault, drift & domain-shift [PDF, Sec 9]."""
    out_path = Path(out_dir)
    out_path.mkdir(parents=True, exist_ok=True)

    # 8 conditions (> 6 required [PDF, Sec 9])
    condition_matrix = {
        "normal": ["normal"],
        "high_count": ["high_count"],
        "low_count": ["low_count"],
        "microcytic": ["microcytic"],
        "macrocytic": ["macrocytic"],
        "high_anisocytosis": ["high_anisocytosis"],
        "clogged_progressive": ["clogged_progressive"],
        "ch2_fault": ["ch2_rail_fault"],
    }
    # 3 noise levels [PDF, Sec 9] [Assumed values]
    noise_levels = {"lowN": 4.5, "medN": 9.0, "highN": 18.0}

    manifest = {
        "dataset_version": DATASET_VERSION,
        "fs_hz": FS_HZ,
        "adc_max": ADC_MAX,
        "default_params": DEFAULT_PARAMS,
        "streams": [],
    }
    seed_counter = 100

    for cname, clist in condition_matrix.items():
        for nname, nstd in noise_levels.items():
            seed_counter += 1
            tag = f"{cname}_{nname}"
            ch1, ch2, gt = generate_stream(
                duration_s=0.020,                   # 20 ms per matrix file [Assumed]
                noise_std=nstd,
                conditions=clist,
                seed=seed_counter,
            )
            save_stream(ch1, ch2, gt, out_path / tag)
            manifest["streams"].append({
                "name": tag,
                "conditions": clist,
                "noise_std": nstd,
                "duration_s": 0.020,
                "n_events": len(gt),
                "seed": seed_counter,
            })

    # Extra required stress, fault, drift & unknown-domain cases [PDF, Sec 4, 6, 7]
    special_runs = [
        ("compound_high_clog", ["high_count", "clogged_progressive"], 0.025, 9.0, None, 501),
        ("burst_20k_100ms", ["burst_20k"], 0.125, 9.0, None, 502),
        ("ch1_fault_test", ["ch1_flatline_fault"], 0.025, 9.0, None, 503),
        ("severe_drift_test", ["severe_drift"], 0.120, 9.0, None, 504),
        (
            "domain_shift_unknown",
            ["normal"],
            0.025,
            9.0,
            {
                "k_cal_counts_per_fl": 9.0,         # Unknown lower Ch1 gain [Assumed]
                "baseline_nominal": 650.0,          # Unknown higher baseline [Assumed]
                "drift_amp": 110.0,                 # Stronger unknown drift [Assumed]
                "sigma_time_us": 2.1,               # Narrower unknown pulse [Assumed]
                "opt_ratio_rbc": 3.40,              # Unknown higher Ch2 optical gain [Assumed]
                "opt_ratio_plt": 1.65,              # Unknown higher Ch2 optical gain [Assumed]
                "opt_ratio_ambig": 2.52,            # Midpoint borderline ratio [Assumed]
            },
            999,
        ),
    ]

    for tag, clist, dur, nstd, p_ovr, sd in special_runs:
        ch1, ch2, gt = generate_stream(
            duration_s=dur, noise_std=nstd, conditions=clist, params=p_ovr, seed=sd
        )
        save_stream(ch1, ch2, gt, out_path / tag)
        manifest["streams"].append({
            "name": tag,
            "conditions": clist,
            "noise_std": nstd,
            "duration_s": dur,
            "n_events": len(gt),
            "params_override": p_ovr,
            "seed": sd,
        })

    with open(out_path / "dataset_manifest.json", "w") as f:
        json.dump(manifest, f, indent=2)

    print(f"Generated {len(manifest['streams'])} streams in '{out_dir}/' + dataset_manifest.json")


if __name__ == "__main__":
    build_days1_5_dataset()