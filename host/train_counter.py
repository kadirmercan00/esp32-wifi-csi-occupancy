"""Leakage-free Cross-Session Wi-Fi CSI Occupancy & People Counter Benchmark."""

import argparse
import collections
import csv
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import joblib
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from sklearn.ensemble import ExtraTreesClassifier, RandomForestClassifier
from sklearn.metrics import accuracy_score, classification_report, confusion_matrix
from sklearn.pipeline import Pipeline
from sklearn.preprocessing import StandardScaler
from sklearn.svm import SVC

HOST_DIR = Path(__file__).resolve().parent
if str(HOST_DIR) not in sys.path:
    sys.path.insert(0, str(HOST_DIR))

from dsp.csi_dsp import extract_valid_lltf, normalize_agc
from dsp.features import extract_window_features
from dsp.two_stage import TwoStageCsiClassifier


@dataclass
class SessionData:
    name: str
    label: str
    ts: np.ndarray
    norm_csi: np.ndarray  # shape (N, 52)
    rssi: np.ndarray      # shape (N,)


def detect_dominant_mac(csv_files: List[Path]) -> str:
    counts: collections.Counter = collections.Counter()
    for f in csv_files:
        with f.open("r", encoding="utf-8") as fh:
            for row in csv.DictReader(fh):
                mac = row.get("mac", "").strip().upper()
                if mac:
                    counts[mac] += 1
    if not counts:
        sys.exit("[ERR] No valid CSI rows found in dataset directory.")
    mac, cnt = counts.most_common(1)[0]
    print(f"[INFO] Auto-detected dominant TX MAC: {mac} ({cnt} frames)")
    return mac


def load_sessions(data_dir: Path, tx_mac: str, trim_sec: float) -> Dict[str, List[SessionData]]:
    csv_files = sorted(data_dir.glob("*.csv"))
    if not csv_files:
        sys.exit(f"[ERR] No CSV files found in {data_dir}")

    sessions_by_label: Dict[str, List[SessionData]] = collections.defaultdict(list)

    for f in csv_files:
        ts_list: List[float] = []
        csi_list: List[np.ndarray] = []
        rssi_list: List[int] = []
        label_val: Optional[str] = None

        with f.open("r", encoding="utf-8") as fh:
            reader = csv.DictReader(fh)
            for row in reader:
                if row.get("mac", "").strip().upper() != tx_mac.upper():
                    continue
                amps = np.fromstring(row.get("amplitudes", ""), sep=" ", dtype=np.float32)
                if amps.size < 52:
                    continue
                norm_vec = normalize_agc(extract_valid_lltf(amps))
                ts_list.append(float(row["host_ts"]))
                csi_list.append(norm_vec)
                rssi_list.append(int(row["rssi"]))
                if label_val is None:
                    label_val = row["label"].strip()

        if len(csi_list) < 100 or label_val is None:
            print(f"[SKIP] {f.name} (valid TX rows={len(csi_list)} < 100)")
            continue

        ts_arr = np.asarray(ts_list, dtype=np.float64)
        csi_arr = np.vstack(csi_list).astype(np.float32)
        rssi_arr = np.asarray(rssi_list, dtype=np.float32)

        t_start = ts_arr[0] + trim_sec
        t_end = ts_arr[-1] - trim_sec
        mask = (ts_arr >= t_start) & (ts_arr <= t_end)
        if np.sum(mask) < 60:
            print(f"[WARN] {f.name} too short after {trim_sec}s trim; using untrimmed data.")
            mask = np.ones_like(ts_arr, dtype=bool)

        sess = SessionData(
            name=f.name,
            label=label_val,
            ts=ts_arr[mask],
            norm_csi=csi_arr[mask],
            rssi=rssi_arr[mask],
        )
        sessions_by_label[label_val].append(sess)
        dur = sess.ts[-1] - sess.ts[0]
        print(f"[LOAD] {f.name:32s} | label={label_val:10s} | kept={sess.norm_csi.shape[0]:4d} frames ({dur:.1f}s)")

    return dict(sessions_by_label)


def compute_baseline_vec(sessions: List[SessionData], empty_label: str = "0_empty") -> np.ndarray:
    empty_chunks = [s.norm_csi for s in sessions if s.label == empty_label]
    if not empty_chunks:
        sys.exit(f"[ERR] Missing '{empty_label}' session in training split for baseline computation.")
    all_empty = np.vstack(empty_chunks)
    return np.mean(all_empty, axis=0).astype(np.float32)


def build_window_dataset(
    sessions: List[SessionData],
    baseline_vec: np.ndarray,
    window_size: int,
    step_size: int,
    use_rssi: bool,
) -> Tuple[np.ndarray, np.ndarray, List[str]]:
    X_rows: List[np.ndarray] = []
    y_rows: List[str] = []
    feat_names: List[str] = []

    for s in sessions:
        n = s.norm_csi.shape[0]
        for start in range(0, n - window_size + 1, step_size):
            end = start + window_size
            csi_win = s.norm_csi[start:end]
            rssi_win = s.rssi[start:end] if use_rssi else None
            vec, names = extract_window_features(csi_win, baseline_vec, rssi_win)
            if not feat_names:
                feat_names = names
            X_rows.append(vec)
            y_rows.append(s.label)

    return np.vstack(X_rows), np.asarray(y_rows), feat_names


def make_models(feat_names: List[str]) -> Dict[str, object]:
    return {
        "RandomForest": Pipeline([
            ("clf", RandomForestClassifier(n_estimators=200, max_depth=12, random_state=42)),
        ]),
        "ExtraTrees": Pipeline([
            ("clf", ExtraTreesClassifier(n_estimators=200, max_depth=12, random_state=42)),
        ]),
        "SVM_RBF": Pipeline([
            ("scaler", StandardScaler()),
            ("clf", SVC(kernel="rbf", C=3.0, probability=True, random_state=42)),
        ]),
        "TwoStage_PI": TwoStageCsiClassifier(feat_names),
    }


def evaluate_cross_session(
    sessions_by_label: Dict[str, List[SessionData]],
    window_size: int,
    step_size: int,
    use_rssi: bool,
) -> Dict[str, dict]:
    fold_a_train: List[SessionData] = []
    fold_a_test: List[SessionData] = []
    fold_b_train: List[SessionData] = []
    fold_b_test: List[SessionData] = []

    for label, sess_list in sorted(sessions_by_label.items()):
        if len(sess_list) < 2:
            sys.exit(f"[ERR] Label '{label}' needs at least 2 sessions for leakage-free validation.")
        fold_a_train.append(sess_list[0])
        fold_a_test.extend(sess_list[1:])
        fold_b_train.extend(sess_list[1:])
        fold_b_test.append(sess_list[0])

    # Strictly per-fold baseline from TRAINING 0_empty only (zero leakage)
    base_a = compute_baseline_vec(fold_a_train)
    X_tr_a, y_tr_a, feat_names = build_window_dataset(fold_a_train, base_a, window_size, step_size, use_rssi)
    X_te_a, y_te_a, _ = build_window_dataset(fold_a_test, base_a, window_size, step_size, use_rssi)

    base_b = compute_baseline_vec(fold_b_train)
    X_tr_b, y_tr_b, _ = build_window_dataset(fold_b_train, base_b, window_size, step_size, use_rssi)
    X_te_b, y_te_b, _ = build_window_dataset(fold_b_test, base_b, window_size, step_size, use_rssi)

    results: Dict[str, dict] = {}
    for model_name in make_models(feat_names):
        m_a = make_models(feat_names)[model_name]
        m_a.fit(X_tr_a, y_tr_a)
        pred_a = m_a.predict(X_te_a)
        acc_a = accuracy_score(y_te_a, pred_a)

        m_b = make_models(feat_names)[model_name]
        m_b.fit(X_tr_b, y_tr_b)
        pred_b = m_b.predict(X_te_b)
        acc_b = accuracy_score(y_te_b, pred_b)

        y_true_all = np.concatenate([y_te_a, y_te_b])
        y_pred_all = np.concatenate([pred_a, pred_b])
        mean_acc = accuracy_score(y_true_all, y_pred_all)

        results[model_name] = {
            "acc_a": acc_a,
            "acc_b": acc_b,
            "mean_acc": mean_acc,
            "y_true": y_true_all,
            "y_pred": y_pred_all,
            "feat_names": feat_names,
            "model_a": m_a,
            "model_b": m_b,
        }
    return results


def save_confusion_matrix_plot(
    y_true: np.ndarray,
    y_pred: np.ndarray,
    labels: List[str],
    title: str,
    out_path: Path,
) -> None:
    out_path.parent.mkdir(parents=True, exist_ok=True)
    cm = confusion_matrix(y_true, y_pred, labels=labels)
    row_sums = cm.sum(axis=1, keepdims=True)
    cm_pct = np.divide(cm.astype(np.float32), np.maximum(row_sums, 1)) * 100.0

    fig, ax = plt.subplots(figsize=(7.2, 5.8), dpi=130, facecolor="#0b1120")
    ax.set_facecolor("#0f172a")
    im = ax.imshow(cm_pct, interpolation="nearest", cmap="Blues", vmin=0, vmax=100)

    cbar = fig.colorbar(im, ax=ax, fraction=0.046, pad=0.04)
    cbar.set_label("Row Recall (%)", color="#cbd5e1")
    cbar.ax.yaxis.set_tick_params(color="#94a3b8", labelcolor="#cbd5e1")

    ax.set(
        xticks=np.arange(len(labels)),
        yticks=np.arange(len(labels)),
        xticklabels=labels,
        yticklabels=labels,
    )
    ax.set_xlabel("Predicted Label", color="#e2e8f0", fontsize=11, labelpad=8)
    ax.set_ylabel("True Label", color="#e2e8f0", fontsize=11, labelpad=8)
    ax.set_title(title, color="#f8fafc", fontsize=12, fontweight="bold", pad=12)
    ax.tick_params(colors="#cbd5e1")

    for i in range(len(labels)):
        for j in range(len(labels)):
            pct = cm_pct[i, j]
            cnt = cm[i, j]
            txt_color = "#f8fafc" if pct > 50 else "#0f172a"
            ax.text(
                j, i, f"{pct:.1f}%\n({cnt})",
                ha="center", va="center", color=txt_color, fontsize=10, fontweight="bold"
            )

    for spine in ax.spines.values():
        spine.set_color("#334155")

    plt.tight_layout()
    fig.savefig(out_path, facecolor=fig.get_facecolor())
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(description="Cross-Session ESP32 Wi-Fi CSI Benchmark")
    parser.add_argument("--data-dir", default="../datasets/raw", help="Directory with labeled CSV files")
    parser.add_argument("--tx-mac", default=None, help="TX MAC filter (auto-detects if omitted)")
    parser.add_argument("--window", type=int, default=40, help="Frames per window (~0.8s @ 50Hz)")
    parser.add_argument("--step", type=int, default=20, help="Sliding window step size")
    parser.add_argument("--trim-sec", type=float, default=6.0, help="Trim start/end seconds per file")
    parser.add_argument("--out-model", default="../models/csi_classifier.joblib", help="Saved model path")
    parser.add_argument("--out-plot", default="../docs/benchmark_confusion_matrix.png", help="Confusion matrix PNG")
    args = parser.parse_args()

    data_dir = (HOST_DIR / args.data_dir).resolve()
    csv_files = sorted(data_dir.glob("*.csv"))
    tx_mac = args.tx_mac or detect_dominant_mac(csv_files)

    sessions_by_label = load_sessions(data_dir, tx_mac, args.trim_sec)
    labels = sorted(sessions_by_label.keys())
    if len(labels) < 2:
        sys.exit("[ERR] Need at least 2 distinct classes to train a classifier.")

    print("\n================ CROSS-SESSION BENCHMARK (ZERO DATA LEAKAGE) ================")
    res_csi = evaluate_cross_session(sessions_by_label, args.window, args.step, use_rssi=False)
    res_both = evaluate_cross_session(sessions_by_label, args.window, args.step, use_rssi=True)

    print(f"{'Feature Set':<14} | {'Model':<14} | {'Fold A':>8} | {'Fold B':>8} | {'Overall':>8}")
    print("-" * 64)
    best_cfg = None
    best_score = -1.0

    for feat_tag, use_rssi, res_dict in (("Pure CSI", False, res_csi), ("CSI + RSSI", True, res_both)):
        for m_name, r in res_dict.items():
            print(
                f"{feat_tag:<14} | {m_name:<14} | "
                f"{r['acc_a']*100:7.2f}% | {r['acc_b']*100:7.2f}% | {r['mean_acc']*100:7.2f}%"
            )
            if r["mean_acc"] > best_score:
                best_score = r["mean_acc"]
                best_cfg = (feat_tag, use_rssi, m_name, r)

    assert best_cfg is not None
    feat_tag, best_use_rssi, best_name, best_res = best_cfg
    print("\n================ BEST MODEL OUT-OF-SESSION REPORT ================")
    print(f"Winner: {feat_tag} + {best_name}  (Overall Cross-Session Accuracy: {best_score*100:.2f}%)\n")
    print(classification_report(best_res["y_true"], best_res["y_pred"], labels=labels, digits=3))
    print("Combined Confusion Matrix (rows=True, cols=Pred):")
    print(confusion_matrix(best_res["y_true"], best_res["y_pred"], labels=labels))

    # Feature importances from best Pure CSI tree model (or overall tree)
    tree_res = res_csi["RandomForest"] if not best_use_rssi else res_both["RandomForest"]
    clf_a = tree_res["model_a"].named_steps["clf"]
    clf_b = tree_res["model_b"].named_steps["clf"]
    avg_imp = 0.5 * (clf_a.feature_importances_ + clf_b.feature_importances_)
    top_idx = np.argsort(avg_imp)[::-1][:10]
    print("\nTop 10 Most Informative CSI Features (RandomForest):")
    for rank, i in enumerate(top_idx, 1):
        print(f"  {rank:2d}. {tree_res['feat_names'][i]:<22s} {avg_imp[i]:.4f}")

    # Plot Confusion Matrix
    out_plot = (HOST_DIR / args.out_plot).resolve()
    save_confusion_matrix_plot(
        best_res["y_true"],
        best_res["y_pred"],
        labels,
        f"ESP32 Wi-Fi CSI Cross-Session Confusion Matrix\n{feat_tag} + {best_name} | Accuracy: {best_score*100:.1f}%",
        out_plot,
    )
    print(f"\n[SAVED] Confusion Matrix plot -> {out_plot}")

    # Train final deployment model on all sessions
    all_sessions = [s for slist in sessions_by_label.values() for s in slist]
    full_base = compute_baseline_vec(all_sessions)
    X_all, y_all, feat_names = build_window_dataset(all_sessions, full_base, args.window, args.step, best_use_rssi)
    final_model = make_models(feat_names)[best_name]
    final_model.fit(X_all, y_all)

    out_model = (HOST_DIR / args.out_model).resolve()
    out_model.parent.mkdir(parents=True, exist_ok=True)
    joblib.dump({
        "model": final_model,
        "model_name": best_name,
        "labels": labels,
        "baseline_vec": full_base,
        "feature_names": feat_names,
        "window_size": args.window,
        "tx_mac": tx_mac,
        "use_rssi": best_use_rssi,
        "cross_session_accuracy": float(best_score),
    }, out_model)
    print(f"[SAVED] Trained deployment model -> {out_model}")


if __name__ == "__main__":
    main()
