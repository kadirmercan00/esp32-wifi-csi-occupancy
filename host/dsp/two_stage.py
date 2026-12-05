"""Two-Stage Position-Invariant Wi-Fi CSI Classifier.

Stage 1: Empty vs Occupied (uses static fingerprint shifts + temporal motion,
         dropping raw absolute band/RSSI means to avoid location overfit).
Stage 2: Occupied activity/count (uses ONLY temporal motion/spectral features so
         sitting still in a brand-new chair never triggers 1_walking).
"""

from typing import List, Sequence

import numpy as np
from sklearn.ensemble import ExtraTreesClassifier

DROP_FOR_OCCUPANCY = frozenset({
    "band0_mean",
    "band1_mean",
    "band2_mean",
    "band3_mean",
    "rssi_mean",
})

MOTION_ONLY_FEATURES = frozenset({
    "std_mean",
    "std_max",
    "std_p90",
    "std_median",
    "iqr_mean",
    "diff_l1_mean",
    "diff_l1_max",
    "band0_std",
    "band1_std",
    "band2_std",
    "band3_std",
    "svd_s0",
    "svd_s1",
    "svd_s0_ratio",
    "fft_low_02_2hz",
    "fft_mid_2_8hz",
    "fft_low_mid_ratio",
    "rssi_std",
    "rssi_ptp",
})


class TwoStageCsiClassifier:
    """Scikit-learn compatible 2-stage position-invariant CSI classifier."""

    def __init__(
        self,
        feature_names: Sequence[str],
        empty_label: str = "0_empty",
        random_state: int = 42,
    ) -> None:
        self.feature_names = list(feature_names)
        self.empty_label = empty_label
        self.random_state = random_state

        self._idx_occ: List[int] = [
            i for i, n in enumerate(self.feature_names) if n not in DROP_FOR_OCCUPANCY
        ]
        self._idx_mot: List[int] = [
            i for i, n in enumerate(self.feature_names) if n in MOTION_ONLY_FEATURES
        ]

        self.occ_clf = ExtraTreesClassifier(
            n_estimators=200, max_depth=10, random_state=random_state
        )
        self.act_clf = ExtraTreesClassifier(
            n_estimators=200, max_depth=10, random_state=random_state
        )
        self.classes_: np.ndarray = np.array([empty_label])

    def fit(self, X: np.ndarray, y: Sequence[str]) -> "TwoStageCsiClassifier":
        X_arr = np.asarray(X, dtype=np.float32)
        y_arr = np.asarray(y)

        y_occ = (y_arr != self.empty_label).astype(np.int32)
        self.occ_clf.fit(X_arr[:, self._idx_occ], y_occ)

        occ_mask = y_arr != self.empty_label
        self.act_clf.fit(X_arr[occ_mask][:, self._idx_mot], y_arr[occ_mask])

        self.classes_ = np.concatenate([
            np.array([self.empty_label]),
            np.asarray(self.act_clf.classes_),
        ])
        return self

    def predict_proba(self, X: np.ndarray) -> np.ndarray:
        X_arr = np.asarray(X, dtype=np.float32)
        occ_proba = self.occ_clf.predict_proba(X_arr[:, self._idx_occ])
        # occ_clf classes are [0 (empty), 1 (occupied)]
        occ_classes = list(self.occ_clf.classes_)
        p_empty = occ_proba[:, occ_classes.index(0)] if 0 in occ_classes else np.zeros(X_arr.shape[0], dtype=np.float32)
        p_occ = occ_proba[:, occ_classes.index(1)] if 1 in occ_classes else (1.0 - p_empty)

        act_proba = self.act_clf.predict_proba(X_arr[:, self._idx_mot])
        out = np.zeros((X_arr.shape[0], self.classes_.size), dtype=np.float32)
        out[:, 0] = p_empty
        for j in range(act_proba.shape[1]):
            out[:, j + 1] = p_occ * act_proba[:, j]

        row_sums = np.sum(out, axis=1, keepdims=True)
        out = np.divide(out, np.maximum(row_sums, 1e-8))
        return out

    def predict(self, X: np.ndarray) -> np.ndarray:
        proba = self.predict_proba(X)
        return self.classes_[np.argmax(proba, axis=1)]
