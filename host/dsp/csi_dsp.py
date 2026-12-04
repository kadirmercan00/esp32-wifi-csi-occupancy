"""CSI Digital Signal Processing (DSP) utilities.

Handles ESP32 802.11n subcarrier selection, per-frame L2 normalization
(removes hardware AGC gain jitter), Hampel spike suppression, and
hybrid Motion + Static Presence detection using an empty-room CSI fingerprint.
"""

from collections import deque
from typing import Deque, Optional, Tuple

import numpy as np

# Active 52 L-LTF subcarriers in ESP32 64-bin FFT layout:
# Drop index 0 (DC), guard band 27..37, and keep 1..26 + 38..63
LLTF_VALID_INDICES = np.array(list(range(1, 27)) + list(range(38, 64)), dtype=np.int32)


def extract_valid_lltf(amplitudes: np.ndarray) -> np.ndarray:
    """Extract the 52 active L-LTF subcarriers (removes DC & null guard bands)."""
    if amplitudes.size < 64:
        padded = np.zeros(64, dtype=np.float32)
        padded[: amplitudes.size] = amplitudes
        amplitudes = padded
    return amplitudes[LLTF_VALID_INDICES].astype(np.float32)


def normalize_agc(vec: np.ndarray) -> np.ndarray:
    """Per-frame L2 normalization to cancel ESP32 hardware AGC step jitter."""
    norm = float(np.linalg.norm(vec))
    if norm < 1e-6:
        return vec
    return vec / norm


def hampel_step(window: np.ndarray, k: float = 3.0) -> np.ndarray:
    """Apply median/MAD Hampel check to the latest sample in a (T, S) window."""
    if window.shape[0] < 5:
        return window[-1]
    med = np.median(window, axis=0)
    mad = np.median(np.abs(window - med), axis=0) + 1e-6
    latest = window[-1].copy()
    outliers = np.abs(latest - med) > (k * 1.4826 * mad)
    latest[outliers] = med[outliers]
    return latest


class PresenceDetector:
    """Hybrid online CSI detector: Motion (temporal variance) + Static Presence (fingerprint shift)."""

    def __init__(
        self,
        window_size: int = 25,
        calib_frames: int = 120,
        motion_mult: float = 3.2,
        static_mult: float = 5.0,
        drift_alpha: float = 0.002,
        hold_frames: int = 150,
    ) -> None:
        self.window_size = window_size
        self.calib_frames = calib_frames
        self.motion_mult = motion_mult
        self.static_mult = static_mult
        self.drift_alpha = drift_alpha
        self.hold_frames = hold_frames
        self._occupied_hold: int = 0

        self._raw_win: Deque[np.ndarray] = deque(maxlen=7)
        self._clean_win: Deque[np.ndarray] = deque(maxlen=window_size)

        self._calib_vecs: list = []
        self._calib_motion: list = []

        self.baseline_vec: Optional[np.ndarray] = None
        self.motion_threshold: float = 0.015
        self.static_threshold: float = 0.050

    @property
    def is_calibrated(self) -> bool:
        return self.baseline_vec is not None

    @property
    def calib_progress(self) -> float:
        return min(1.0, len(self._calib_vecs) / float(self.calib_frames))

    def reset_calibration(self) -> None:
        self._calib_vecs.clear()
        self._calib_motion.clear()
        self.baseline_vec = None

    def process(self, raw_amplitudes: np.ndarray) -> Tuple[np.ndarray, float, float, str]:
        """Process one CSI amplitude frame.

        Returns:
            (normalized_subcarriers[52], motion_ratio, static_ratio, state_str)
            where ratios >= 1.0 exceed their calibrated empty-room thresholds,
            and state_str is one of: 'CALIBRATING', 'EMPTY', 'OCCUPIED (STATIC)', 'MOTION'
        """
        vec = normalize_agc(extract_valid_lltf(raw_amplitudes))
        self._raw_win.append(vec)

        if len(self._raw_win) >= 5:
            clean = hampel_step(np.array(self._raw_win))
        else:
            clean = vec

        self._clean_win.append(clean)

        if len(self._clean_win) < 5:
            return clean, 0.0, 0.0, "CALIBRATING"

        mat = np.array(self._clean_win)
        motion_score = float(np.mean(np.std(mat, axis=0)))

        if not self.is_calibrated:
            self._calib_vecs.append(clean)
            self._calib_motion.append(motion_score)
            if len(self._calib_vecs) >= self.calib_frames:
                vecs = np.array(self._calib_vecs, dtype=np.float32)
                self.baseline_vec = np.mean(vecs, axis=0)

                m_arr = np.array(self._calib_motion, dtype=np.float32)
                m_mean = float(np.mean(m_arr))
                m_std = float(np.std(m_arr)) + 1e-4
                self.motion_threshold = max(m_mean + self.motion_mult * m_std, m_mean * 1.6)

                dists = np.linalg.norm(vecs - self.baseline_vec, axis=1)
                d_mean = float(np.mean(dists))
                d_std = float(np.std(dists)) + 1e-4
                self.static_threshold = max(d_mean + self.static_mult * d_std, d_mean * 1.8)
            return clean, 0.0, 0.0, "CALIBRATING"

        # Smoothed recent fingerprint vs empty-room baseline
        recent_mean = np.mean(mat[-10:], axis=0)
        static_dist = float(np.linalg.norm(recent_mean - self.baseline_vec))

        motion_ratio = motion_score / self.motion_threshold
        static_ratio = static_dist / self.static_threshold

        if motion_ratio >= 1.0:
            self._occupied_hold = self.hold_frames
            state = "MOTION"
        elif static_ratio >= 1.0:
            self._occupied_hold = self.hold_frames
            state = "OCCUPIED (STATIC)"
        elif self._occupied_hold > 0:
            self._occupied_hold -= 1
            state = "OCCUPIED (STATIC)"
        else:
            state = "EMPTY"
            # ONLY adapt empty-room baseline when confirmed EMPTY (never absorb a static person!)
            if motion_ratio < 0.75 and static_ratio < 0.85:
                self.baseline_vec = (1.0 - self.drift_alpha) * self.baseline_vec + self.drift_alpha * recent_mean

        return clean, motion_ratio, static_ratio, state
