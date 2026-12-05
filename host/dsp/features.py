"""Shared sliding-window CSI feature extraction for training and live inference."""

from typing import List, Optional, Tuple

import numpy as np

from dsp.csi_dsp import extract_valid_lltf, normalize_agc  # noqa: F401 (re-exported)

SUBBAND_SLICES = (
    slice(0, 13),
    slice(13, 26),
    slice(26, 39),
    slice(39, 52),
)


def extract_window_features(
    norm_window: np.ndarray,
    baseline_vec: np.ndarray,
    rssi_window: Optional[np.ndarray] = None,
    fs: float = 50.0,
) -> Tuple[np.ndarray, List[str]]:
    """Extract physically grounded features from one AGC-normalized CSI window.

    Args:
        norm_window: Shape (W, 52) array of AGC-normalized active L-LTF subcarriers.
        baseline_vec: Shape (52,) mean normalized vector from training 0_empty frames.
        rssi_window: Optional shape (W,) RSSI values in dBm.
        fs: Nominal sampling rate in Hz (default 50.0).

    Returns:
        (feature_vector_float32, feature_names)
    """
    win = np.asarray(norm_window, dtype=np.float32)
    base = np.asarray(baseline_vec, dtype=np.float32)

    feats: List[float] = []
    names: List[str] = []

    # 1. Temporal motion statistics (7)
    sub_std = np.std(win, axis=0)
    q75, q25 = np.percentile(win, [75, 25], axis=0)
    sub_iqr = q75 - q25
    frame_diff_l1 = np.mean(np.abs(np.diff(win, axis=0)), axis=1) if win.shape[0] > 1 else np.zeros(1, dtype=np.float32)

    temporal_items = (
        ("std_mean", float(np.mean(sub_std))),
        ("std_max", float(np.max(sub_std))),
        ("std_p90", float(np.percentile(sub_std, 90))),
        ("std_median", float(np.median(sub_std))),
        ("iqr_mean", float(np.mean(sub_iqr))),
        ("diff_l1_mean", float(np.mean(frame_diff_l1))),
        ("diff_l1_max", float(np.max(frame_diff_l1))),
    )
    for k, v in temporal_items:
        feats.append(v)
        names.append(k)

    # 2. 4 frequency sub-bands: mean amplitude (4) + temporal std (4)
    win_mean = np.mean(win, axis=0)
    for idx, sl in enumerate(SUBBAND_SLICES):
        feats.append(float(np.mean(win_mean[sl])))
        names.append(f"band{idx}_mean")
    for idx, sl in enumerate(SUBBAND_SLICES):
        feats.append(float(np.mean(sub_std[sl])))
        names.append(f"band{idx}_std")

    # 3. Empty-room fingerprint shift (8)
    diff_base = win_mean - base
    l2_dist = float(np.linalg.norm(diff_base))
    l1_dist = float(np.sum(np.abs(diff_base)))
    max_shift = float(np.max(np.abs(diff_base)))
    denom = float(np.linalg.norm(win_mean) * np.linalg.norm(base)) + 1e-8
    cos_dist = float(1.0 - np.dot(win_mean, base) / denom)

    shift_items = (
        ("base_l2_dist", l2_dist),
        ("base_l1_dist", l1_dist),
        ("base_max_shift", max_shift),
        ("base_cos_dist", cos_dist),
    )
    for k, v in shift_items:
        feats.append(v)
        names.append(k)

    for idx, sl in enumerate(SUBBAND_SLICES):
        feats.append(float(np.linalg.norm(diff_base[sl])))
        names.append(f"band{idx}_l2_shift")

    # 4. Cross-subcarrier PCA / SVD coherence (3)
    centered = win - win_mean
    u, s, _ = np.linalg.svd(centered, full_matrices=False)
    s0 = float(s[0]) if s.size > 0 else 0.0
    s1 = float(s[1]) if s.size > 1 else 0.0
    s_ratio = float(s0 / (np.sum(s) + 1e-6)) if s.size > 0 else 0.0
    feats.extend([s0, s1, s_ratio])
    names.extend(["svd_s0", "svd_s1", "svd_s0_ratio"])

    # 5. Temporal spectral band energy on top-1 PCA projection (3)
    proj = (u[:, 0] * s0) if s.size > 0 else np.zeros(win.shape[0], dtype=np.float32)
    proj = proj - np.mean(proj)
    freqs = np.fft.rfftfreq(proj.size, d=1.0 / fs)
    power = (np.abs(np.fft.rfft(proj)) ** 2) / max(1, proj.size)
    low_mask = (freqs >= 0.2) & (freqs <= 2.0)
    mid_mask = (freqs > 2.0) & (freqs <= 8.0)
    p_low = float(np.sum(power[low_mask])) if np.any(low_mask) else 0.0
    p_mid = float(np.sum(power[mid_mask])) if np.any(mid_mask) else 0.0
    p_ratio = float(p_low / (p_mid + 1e-6))
    feats.extend([p_low, p_mid, p_ratio])
    names.extend(["fft_low_02_2hz", "fft_mid_2_8hz", "fft_low_mid_ratio"])

    # 6. Optional RSSI features (3)
    if rssi_window is not None:
        r_arr = np.asarray(rssi_window, dtype=np.float32)
        feats.extend([
            float(np.mean(r_arr)),
            float(np.std(r_arr)),
            float(np.max(r_arr) - np.min(r_arr)),
        ])
        names.extend(["rssi_mean", "rssi_std", "rssi_ptp"])

    return np.asarray(feats, dtype=np.float32), names
