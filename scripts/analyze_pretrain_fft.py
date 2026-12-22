"""FFT peak analysis on V038 pre_train evaluation rollouts.

Reads metrics.csv files from mjlab_pikachu/evaluation/pikachu_v038_preview/results/
and saves docs/resonance_report/fft_data.json.
"""

from __future__ import annotations

import csv
import json
from pathlib import Path
from typing import Any

import numpy as np
from scipy.signal import detrend, find_peaks

ROOT = Path(__file__).resolve().parents[1]
EVAL_DIR = (
    ROOT.parent
    / "pikachu_playground/mjlab_pikachu/evaluation/pikachu_v038_preview/results"
)
OUT = ROOT / "docs/resonance_report"

CASES = [
    ("biped_forward_020_verified", "双足前进 0.20 m/s"),
    ("biped_forward_p80", "双足高速前进 (p80)"),
    ("biped_backward_015", "双足后退 -0.15 m/s"),
    ("biped_left_p80", "双足左移 (p80)"),
    ("biped_right_p80", "双足右移 (p80)"),
    ("biped_yaw_pos_p80", "双足左转 (p80)"),
    ("biped_push_x_10n", "双足 +10N 推扰"),
    ("biped_push_neg_x_10n", "双足 -10N 推扰"),
    ("biped_stand", "双足站立"),
    ("crawl_forward_020", "四足前进 0.20 m/s"),
    ("crawl_push_y_10n", "四足侧推 +10N"),
]

TARGET_CHANNELS = [
    ("left_hip_pitch", "q_left_hip_pitch_joint", "左髋俯仰"),
    ("right_hip_pitch", "q_right_hip_pitch_joint", "右髋俯仰"),
    ("left_knee", "q_left_knee_joint", "左膝"),
    ("right_knee", "q_right_knee_joint", "右膝"),
    ("left_ankle", "q_left_ankle_joint", "左踝俯仰"),
    ("right_ankle", "q_right_ankle_joint", "右踝俯仰"),
    ("left_hip_roll", "q_left_hip_roll_joint", "左髋横滚"),
    ("right_hip_roll", "q_right_hip_roll_joint", "右髋横滚"),
    ("height_m", "height_m", "机身高度"),
    ("tilt_deg", "tilt_deg", "机身倾角"),
    ("vy_body_m_s", "vy_body_m_s", "侧向速度 vy"),
    ("wz_body_rad_s", "wz_body_rad_s", "偏航角速度 wz"),
]


def load_csv(path: Path) -> tuple[np.ndarray, dict[str, np.ndarray]]:
    with path.open(encoding="utf-8") as f:
        reader = csv.DictReader(f)
        cols: dict[str, list[float]] = {k: [] for k in reader.fieldnames or []}
        for row in reader:
            for k, v in row.items():
                try:
                    cols[k].append(float(v))
                except (ValueError, TypeError):
                    cols[k].append(np.nan)
    data = {k: np.asarray(v, dtype=np.float64) for k, v in cols.items()}
    return data["sim_time_s"], data


def compute_fft(t: np.ndarray, y: np.ndarray, fs: float) -> tuple[np.ndarray, np.ndarray]:
    # Skip initial 1.0 s transient for steady gait cases when duration > 4 s
    if t[-1] - t[0] > 4.0:
        mask = t >= (t[0] + 1.0)
        y = y[mask]
    y = np.nan_to_num(y, nan=0.0)
    y = detrend(y, type="linear")
    n = len(y)
    win = np.hanning(n)
    cg = np.mean(win)
    # Zero-pad to improve frequency resolution display (4x)
    nfft = int(2 ** np.ceil(np.log2(max(n * 4, 1024))))
    spec = np.fft.rfft(y * win, n=nfft)
    freqs = np.fft.rfftfreq(nfft, d=1.0 / fs)
    amp = (2.0 / (n * cg)) * np.abs(spec)
    amp[0] *= 0.5
    return freqs, amp


def top_peaks(freqs: np.ndarray, amp: np.ndarray, f_min: float = 0.25, f_max: float = 20.0, k: int = 3):
    mask = (freqs >= f_min) & (freqs <= f_max)
    f_sub, a_sub = freqs[mask], amp[mask]
    if len(f_sub) < 5 or np.max(a_sub) < 1e-9:
        return []
    dist = max(1, int(0.25 / (f_sub[1] - f_sub[0] + 1e-12)))
    idx, _ = find_peaks(a_sub, distance=dist, prominence=np.max(a_sub) * 0.08)
    if len(idx) == 0:
        idx = np.array([int(np.argmax(a_sub))])
    order = idx[np.argsort(-a_sub[idx])][:k]
    return [
        {"freq_hz": round(float(f_sub[i]), 3), "amp": round(float(a_sub[i]), 5)}
        for i in order
    ]


def main() -> None:
    results: dict[str, Any] = {}
    print("=== Pre-train V038 Evaluation FFT Analysis ===")
    for key, label in CASES:
        csv_path = EVAL_DIR / key / "metrics.csv"
        if not csv_path.exists():
            print(f"  [skip] missing {csv_path}")
            continue
        t, data = load_csv(csv_path)
        dt = float(np.median(np.diff(t)))
        fs = 1.0 / dt
        dur = float(t[-1] - t[0])

        # Use unified display grid 0.1 - 15.0 Hz for HTML plots
        grid_f = np.linspace(0.1, 15.0, 300)
        channels_out = {}
        for short, col_name, zh in TARGET_CHANNELS:
            if col_name not in data:
                continue
            y = data[col_name]
            # Convert joint angles from rad -> deg for readability
            unit = "deg" if col_name.startswith("q_") else ("m" if col_name == "height_m" else ("deg" if "deg" in col_name else ""))
            y_plot = np.rad2deg(y) if col_name.startswith("q_") else y
            freqs, amp = compute_fft(t, y_plot, fs)
            peaks = top_peaks(freqs, amp, f_min=0.25, f_max=15.0, k=4)
            amp_grid = np.interp(grid_f, freqs, amp)
            channels_out[short] = {
                "label": zh,
                "unit": unit,
                "rms": round(float(np.std(y_plot)), 4),
                "ptp": round(float(np.ptp(y_plot)), 4),
                "peaks": peaks,
                "amp": np.round(amp_grid, 5).tolist(),
            }

        results[key] = {
            "label": label,
            "n_samples": int(len(t)),
            "duration_s": round(dur, 2),
            "fs_hz": round(fs, 2),
            "nyquist_hz": round(fs / 2.0, 2),
            "freq_grid_hz": np.round(grid_f, 3).tolist(),
            "channels": channels_out,
        }
        lk_p = channels_out.get("left_knee", {}).get("peaks", [])
        hp_p = channels_out.get("left_hip_pitch", {}).get("peaks", [])
        tl_p = channels_out.get("tilt_deg", {}).get("peaks", [])
        print(
            f"[{key:26s}] N={len(t):4d} dur={dur:5.2f}s fs={fs:4.1f}Hz | "
            f"L_knee={[p['freq_hz'] for p in lk_p[:3]]} | "
            f"L_hip={[p['freq_hz'] for p in hp_p[:3]]} | "
            f"tilt={[p['freq_hz'] for p in tl_p[:3]]}"
        )

    out_path = OUT / "fft_data.json"
    out_path.write_text(json.dumps(results, ensure_ascii=False), encoding="utf-8")
    print(f"Saved {out_path} ({out_path.stat().st_size / 1024:.1f} KB)")


if __name__ == "__main__":
    main()
