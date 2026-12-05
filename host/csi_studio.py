"""ESP32 Wi-Fi CSI Studio — Unified PyQt5 App (Live CSI Heatmap + Fleet OTA Manager)."""

import collections
import csv
import functools
import http.server
import json
import os
import re
import socket
import socketserver
import subprocess
import sys
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path
from typing import Dict, List, Optional

try:
    import joblib
except ImportError:
    joblib = None

import matplotlib
matplotlib.use("Qt5Agg")
import numpy as np
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure
from PyQt5.QtCore import Qt, QThread, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QFont
from PyQt5.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QSizePolicy,
    QTableWidget,
    QTableWidgetItem,
    QTabWidget,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)
from serial.tools import list_ports

# Ensure local imports work regardless of current working directory
HOST_DIR = Path(__file__).resolve().parent
REPO_ROOT = HOST_DIR.parent
if str(HOST_DIR) not in sys.path:
    sys.path.insert(0, str(HOST_DIR))

from csi_receiver import open_serial_clean, parse_csi_line
from dsp.csi_dsp import PresenceDetector
from dsp.features import extract_valid_lltf, extract_window_features, normalize_agc

CSI_UDP_PORT = 5555
FLEET_FEEDBACK_PORT = 5556
FLEET_CMD_PORT = 5557
OTA_HTTP_PORT = 8088
DEFAULT_FQBN = "esp32:esp32:esp32"

TX_SKETCH_DIR = REPO_ROOT / "firmware" / "arduino" / "tx_node"
RX_SKETCH_DIR = REPO_ROOT / "firmware" / "arduino" / "rx_node"
OTA_BUILD_DIR = REPO_ROOT / "firmware" / "arduino" / "_ota_build"
DEFAULT_MODEL_PATH = REPO_ROOT / "models" / "csi_classifier.joblib"

DARK_STYLESHEET = """
QMainWindow, QWidget {
    background-color: #0b1120;
    color: #e2e8f0;
    font-family: 'Segoe UI', sans-serif;
    font-size: 10pt;
}
QTabWidget::pane {
    border: 1px solid #1e293b;
    background-color: #0f172a;
    border-radius: 6px;
}
QTabBar::tab {
    background-color: #111827;
    color: #94a3b8;
    min-width: 150px;
    padding: 10px 22px;
    margin-right: 4px;
    border-top-left-radius: 6px;
    border-top-right-radius: 6px;
    border: 1px solid #1e293b;
    border-bottom: none;
    font-weight: 600;
}
QTabBar::tab:selected {
    background-color: #1e293b;
    color: #38bdf8;
    border-color: #334155;
}
QTabBar::tab:hover:!selected {
    background-color: #172033;
    color: #e2e8f0;
}
QPushButton {
    background-color: #1e293b;
    color: #e2e8f0;
    border: 1px solid #334155;
    border-radius: 5px;
    padding: 6px 12px;
    font-weight: 600;
}
QPushButton:hover {
    background-color: #273549;
    border-color: #38bdf8;
}
QPushButton:pressed {
    background-color: #0f172a;
}
QPushButton:disabled {
    background-color: #111827;
    color: #475569;
    border-color: #1e293b;
}
QComboBox, QLineEdit {
    background-color: #111827;
    color: #f1f5f9;
    border: 1px solid #334155;
    border-radius: 5px;
    padding: 5px 8px;
}
QComboBox:hover, QLineEdit:hover {
    border-color: #38bdf8;
}
QComboBox QAbstractItemView {
    background-color: #111827;
    color: #f1f5f9;
    selection-background-color: #1d4ed8;
}
QTableWidget {
    background-color: #0f172a;
    alternate-background-color: #131c31;
    color: #e2e8f0;
    gridline-color: #1e293b;
    border: 1px solid #1e293b;
    border-radius: 6px;
    selection-background-color: #1e3a5f;
    selection-color: #ffffff;
}
QHeaderView::section {
    background-color: #111827;
    color: #94a3b8;
    padding: 6px;
    border: none;
    border-bottom: 1px solid #1e293b;
    border-right: 1px solid #1e293b;
    font-weight: 700;
}
QTextEdit {
    background-color: #090e1a;
    color: #e2e8f0;
    border: 1px solid #1e293b;
    border-radius: 6px;
    padding: 6px;
}
QCheckBox {
    spacing: 6px;
    color: #cbd5e1;
}
QGroupBox {
    background-color: #0f172a;
    border: 1px solid #1e293b;
    border-radius: 8px;
    margin-top: 10px;
    padding: 10px 9px 8px 9px;
    font-weight: 700;
    color: #64748b;
}
QGroupBox::title {
    subcontrol-origin: margin;
    subcontrol-position: top left;
    left: 12px;
    padding: 0 6px;
    color: #64748b;
    letter-spacing: 1px;
}
QPushButton#primary {
    background-color: #2563eb;
    border: 1px solid #3b82f6;
    color: #ffffff;
}
QPushButton#primary:hover {
    background-color: #1d4ed8;
}
QLabel {
    color: #cbd5e1;
}
"""


def get_local_ip() -> str:
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except Exception:
        return "127.0.0.1"


def get_broadcast_ip(local_ip: str) -> str:
    parts = local_ip.split(".")
    if len(parts) == 4 and local_ip != "127.0.0.1":
        return f"{parts[0]}.{parts[1]}.{parts[2]}.255"
    return "255.255.255.255"


def read_fw_version(sketch_dir: Path) -> str:
    ino = sketch_dir / f"{sketch_dir.name}.ino"
    if not ino.exists():
        return "unknown"
    txt = ino.read_text(encoding="utf-8", errors="ignore")
    m = re.search(r'#define\s+FW_VERSION\s+"([^"]+)"', txt)
    return m.group(1) if m else "unknown"


def read_default_ota_token() -> str:
    for d in (RX_SKETCH_DIR, TX_SKETCH_DIR):
        sec = d / "secrets.h"
        if sec.exists():
            txt = sec.read_text(encoding="utf-8", errors="ignore")
            m = re.search(r'#define\s+OTA_TOKEN\s+"([^"]+)"', txt)
            if m:
                return m.group(1)
    return "csi-ota-2026"


class LoggingHttpHandler(http.server.SimpleHTTPRequestHandler):
    log_callback = None

    def log_message(self, format, *args):
        if self.log_callback is not None:
            msg = format % args
            self.log_callback(f"[HTTP] {self.client_address[0]} -> {msg}")


class LocalOtaHttpServer:
    """Background HTTP server serving compiled .bin files from OTA_BUILD_DIR."""

    def __init__(self, directory: Path, port: int = OTA_HTTP_PORT, log_callback=None) -> None:
        self.directory = directory
        self.port = port
        self.log_callback = log_callback
        self._httpd: Optional[socketserver.TCPServer] = None
        self._thread: Optional[threading.Thread] = None

    def start(self) -> None:
        if self._httpd is not None:
            return
        self.directory.mkdir(parents=True, exist_ok=True)
        cb = self.log_callback

        class BoundHandler(LoggingHttpHandler):
            log_callback = staticmethod(cb) if cb else None

        handler = functools.partial(BoundHandler, directory=str(self.directory))
        socketserver.TCPServer.allow_reuse_address = True
        self._httpd = socketserver.TCPServer(("0.0.0.0", self.port), handler)
        self._thread = threading.Thread(target=self._httpd.serve_forever, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        if self._httpd is not None:
            self._httpd.shutdown()
            self._httpd.server_close()
            self._httpd = None


class CompileWorker(QThread):
    """Runs arduino-cli compile --output-dir in background thread."""

    log_line = pyqtSignal(str)
    finished_ok = pyqtSignal(str, str, str)  # role, bin_filename, fw_version
    finished_err = pyqtSignal(str)

    def __init__(self, role: str, sketch_dir: Path, fqbn: str = DEFAULT_FQBN) -> None:
        super().__init__()
        self.role = role
        self.sketch_dir = sketch_dir
        self.fqbn = fqbn

    def run(self) -> None:
        fw_ver = read_fw_version(self.sketch_dir)
        out_dir = OTA_BUILD_DIR / self.role
        out_dir.mkdir(parents=True, exist_ok=True)

        cmd = [
            "arduino-cli",
            "compile",
            "--fqbn",
            self.fqbn,
            "--output-dir",
            str(out_dir),
            str(self.sketch_dir),
        ]
        self.log_line.emit(f"[BUILD] Compiling {self.role} (v{fw_ver})...")
        try:
            proc = subprocess.run(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                encoding="utf-8",
                errors="replace",
            )
            if proc.returncode != 0:
                self.finished_err.emit(proc.stdout[-800:] if proc.stdout else "Compile failed")
                return

            bin_src = out_dir / f"{self.sketch_dir.name}.ino.bin"
            if not bin_src.exists():
                self.finished_err.emit(f"Compiled binary not found: {bin_src}")
                return

            rel_url_path = f"{self.role}/{bin_src.name}"
            self.finished_ok.emit(self.role, rel_url_path, fw_ver)
        except Exception as exc:
            self.finished_err.emit(str(exc))


class LiveCsiTab(QWidget):
    """Tab 1: Live AGC-normalized 52-subcarrier CSI Heatmap + Hybrid Presence + CSV Recorder."""

    def __init__(self) -> None:
        super().__init__()
        self.window_frames = 150
        self.n_subcarriers = 52
        self.detector = PresenceDetector(window_size=25, calib_frames=120, motion_mult=3.2, static_mult=5.0)

        self.buffer = deque(
            [np.zeros(self.n_subcarriers, dtype=np.float32) for _ in range(self.window_frames)],
            maxlen=self.window_frames,
        )
        self.motion_buf = deque([0.0] * self.window_frames, maxlen=self.window_frames)
        self.static_buf = deque([0.0] * self.window_frames, maxlen=self.window_frames)

        self._sock: Optional[socket.socket] = None
        self._running = False
        self._last_state = "WAITING"
        self._pkt_count = 0
        self._fps_t0 = time.monotonic()
        self._last_rssi = 0

        # CSV recording state
        self._rec_file = None
        self._rec_writer = None
        self._rec_path: Optional[Path] = None
        self._rec_label = "0_empty"
        self._rec_frames = 0

        # Auto-TX-MAC filter & live AI classifier state
        self._locked_tx_mac: Optional[str] = None
        self._mac_counts: collections.Counter = collections.Counter()
        self._ai_model = None
        self._ai_labels: List[str] = []
        self._ai_baseline: Optional[np.ndarray] = None
        self._ai_window: int = 40
        self._ai_use_rssi: bool = True
        self._ai_csi_buf: deque = deque(maxlen=self._ai_window)
        self._ai_rssi_buf: deque = deque(maxlen=self._ai_window)
        self._ai_ema_proba: Optional[np.ndarray] = None
        self._ai_step_cnt: int = 0

        self._build_ui()
        self._load_ai_model()

        self._timer = QTimer(self)
        self._timer.timeout.connect(self._poll_csi)
        self.start_udp()

    def _build_ui(self) -> None:
        # Layout: [ big plots (stretch) | slim control sidebar (fixed width) ]
        root = QHBoxLayout(self)
        root.setContentsMargins(8, 8, 8, 8)
        root.setSpacing(10)

        plot_col = QVBoxLayout()
        plot_col.setContentsMargins(0, 0, 0, 0)
        root.addLayout(plot_col, stretch=1)

        sidebar = QWidget()
        sidebar.setFixedWidth(275)
        side = QVBoxLayout(sidebar)
        side.setContentsMargins(0, 0, 0, 0)
        side.setSpacing(6)
        root.addWidget(sidebar)

        # --- Sidebar card 1: detection status ---
        box_status = QGroupBox("DETECTION STATUS")
        lay_status = QVBoxLayout(box_status)
        lay_status.setContentsMargins(6, 6, 6, 6)
        self.lbl_status = QLabel("WAITING FOR\nCSI PACKETS (UDP:5555)")
        self.lbl_status.setAlignment(Qt.AlignCenter)
        self.lbl_status.setWordWrap(True)
        self.lbl_status.setMinimumHeight(58)
        self.lbl_status.setFont(QFont("Segoe UI", 11, QFont.Bold))
        self.lbl_status.setStyleSheet(
            "background-color: #334155; color: #f8fafc; padding: 6px; border-radius: 7px;"
        )
        lay_status.addWidget(self.lbl_status)
        side.addWidget(box_status)

        # --- Sidebar card 2: live AI classifier ---
        box_ai = QGroupBox("AI CLASSIFIER")
        lay_ai = QVBoxLayout(box_ai)
        lay_ai.setContentsMargins(6, 6, 6, 6)
        lay_ai.setSpacing(5)
        self.lbl_ai = QLabel("AI: WAITING WINDOW")
        self.lbl_ai.setAlignment(Qt.AlignCenter)
        self.lbl_ai.setWordWrap(True)
        self.lbl_ai.setMinimumHeight(58)
        self.lbl_ai.setFont(QFont("Segoe UI", 11, QFont.Bold))
        self.lbl_ai.setStyleSheet(
            "background-color: #1e293b; color: #94a3b8; padding: 6px; border-radius: 7px;"
        )
        lay_ai.addWidget(self.lbl_ai)

        self.lbl_ai_probs = QLabel("Model loading...")
        self.lbl_ai_probs.setWordWrap(True)
        self.lbl_ai_probs.setFont(QFont("Consolas", 8))
        self.lbl_ai_probs.setStyleSheet("color: #94a3b8;")
        lay_ai.addWidget(self.lbl_ai_probs)

        self.btn_reload_model = QPushButton("Reload AI Model")
        self.btn_reload_model.clicked.connect(self._load_ai_model)
        lay_ai.addWidget(self.btn_reload_model)
        side.addWidget(box_ai)

        # --- Sidebar card 3: live link metrics ---
        box_stats = QGroupBox("LINK METRICS")
        lay_stats = QVBoxLayout(box_stats)
        lay_stats.setContentsMargins(8, 6, 8, 6)
        self.lbl_stats = QLabel("0.0 Hz | RSSI -- dBm\nTX auto-locking...")
        self.lbl_stats.setFont(QFont("Consolas", 10, QFont.Bold))
        self.lbl_stats.setStyleSheet("color: #38bdf8;")
        lay_stats.addWidget(self.lbl_stats)
        side.addWidget(box_stats)

        # --- Sidebar card 4: controls ---
        box_ctrl = QGroupBox("CONTROLS")
        lay_ctrl = QVBoxLayout(box_ctrl)
        lay_ctrl.setContentsMargins(6, 6, 6, 6)
        lay_ctrl.setSpacing(5)
        self.btn_toggle = QPushButton("Stop UDP:5555")
        self.btn_toggle.clicked.connect(self._toggle_udp)
        lay_ctrl.addWidget(self.btn_toggle)

        self.btn_calib = QPushButton("Re-Calibrate (C)")
        self.btn_calib.setObjectName("primary")
        self.btn_calib.clicked.connect(self.recalibrate)
        lay_ctrl.addWidget(self.btn_calib)
        side.addWidget(box_ctrl)

        # --- Sidebar card 5: dataset recorder ---
        box_rec = QGroupBox("DATASET RECORDER")
        lay_rec = QVBoxLayout(box_rec)
        lay_rec.setContentsMargins(6, 6, 6, 6)
        lay_rec.setSpacing(5)
        self.cmb_label = QComboBox()
        self.cmb_label.addItems(["0_empty", "1_sitting", "1_walking", "2_people", "3_people"])
        lay_rec.addWidget(self.cmb_label)
        self.btn_record = QPushButton("Start CSV Record")
        self.btn_record.clicked.connect(self._toggle_record)
        lay_rec.addWidget(self.btn_record)

        self.lbl_rec_info = QLabel("")
        self.lbl_rec_info.setWordWrap(True)
        self.lbl_rec_info.setFont(QFont("Consolas", 8))
        self.lbl_rec_info.setStyleSheet("color: #4ade80;")
        lay_rec.addWidget(self.lbl_rec_info)
        side.addWidget(box_rec)

        side.addStretch(1)
        layout = plot_col

        # Embedded Matplotlib figure (dark theme, fills all available space)
        self.fig = Figure(figsize=(10, 6.5), dpi=100, facecolor="#0f172a", constrained_layout=True)
        self.canvas = FigureCanvas(self.fig)
        self.canvas.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        gs = self.fig.add_gridspec(2, 1, height_ratios=[2.2, 1.0])
        self.ax_map = self.fig.add_subplot(gs[0], facecolor="#090e1a")
        self.ax_det = self.fig.add_subplot(gs[1], sharex=self.ax_map, facecolor="#090e1a")

        self.img = self.ax_map.imshow(
            np.array(self.buffer).T,
            aspect="auto",
            origin="lower",
            cmap="viridis",
            vmin=0.0,
            vmax=0.28,
        )
        self.ax_map.set_title("AGC-Normalized 52 Active Subcarriers (802.11n OFDM)", color="#f1f5f9", pad=8)
        self.ax_map.set_ylabel("Subcarrier (0..51)", color="#cbd5e1")
        cbar = self.fig.colorbar(self.img, ax=self.ax_map)
        cbar.set_label("Normalized Amp", color="#cbd5e1")
        cbar.ax.yaxis.set_tick_params(color="#94a3b8", labelcolor="#cbd5e1")

        x_axis = range(self.window_frames)
        (self.motion_line,) = self.ax_det.plot(x_axis, list(self.motion_buf), color="#38bdf8", lw=2.0, label="Motion (M)")
        (self.static_line,) = self.ax_det.plot(x_axis, list(self.static_buf), color="#fb923c", lw=2.0, label="Static Shift (S)")
        self.ax_det.axhline(1.0, color="#f87171", ls="--", lw=1.4, label="Threshold (1.0)")
        self.ax_det.set_ylim(0, 3.0)
        self.ax_det.set_xlabel("Frame History (Time)", color="#cbd5e1")
        self.ax_det.set_ylabel("Ratio", color="#cbd5e1")
        self.ax_det.grid(True, color="#1e293b", alpha=0.8)
        leg = self.ax_det.legend(loc="upper left", ncol=3, fontsize=9, facecolor="#111827", edgecolor="#334155")
        for txt in leg.get_texts():
            txt.set_color("#e2e8f0")

        for ax in (self.ax_map, self.ax_det):
            ax.tick_params(colors="#94a3b8")
            for spine in ax.spines.values():
                spine.set_color("#334155")

        layout.addWidget(self.canvas)

    def start_udp(self) -> None:
        if self._running:
            return
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind(("0.0.0.0", CSI_UDP_PORT))
            sock.setblocking(False)
            self._sock = sock
            self._running = True
            self._timer.start(50)
            self.btn_toggle.setText(f"Stop UDP:{CSI_UDP_PORT}")
        except OSError as exc:
            QMessageBox.critical(self, "UDP Error", f"Could not bind UDP:{CSI_UDP_PORT}: {exc}")

    def stop_udp(self) -> None:
        self._timer.stop()
        self._running = False
        if self._sock is not None:
            self._sock.close()
            self._sock = None
        self.btn_toggle.setText(f"Start UDP:{CSI_UDP_PORT}")
        self._stop_record()

    def _toggle_udp(self) -> None:
        if self._running:
            self.stop_udp()
        else:
            self.start_udp()

    def recalibrate(self) -> None:
        self.detector.reset_calibration()
        self._last_state = "CALIBRATING"

    def set_tx_mac(self, mac: str) -> None:
        clean_mac = mac.strip().upper()
        if clean_mac and clean_mac != "?" and self._locked_tx_mac != clean_mac:
            self._locked_tx_mac = clean_mac

    def _load_ai_model(self) -> None:
        if joblib is None:
            self._ai_model = None
            self.lbl_ai.setText("AI: joblib missing")
            self.lbl_ai_probs.setText("Install joblib & scikit-learn")
            return

        if not DEFAULT_MODEL_PATH.exists():
            self._ai_model = None
            self.lbl_ai.setText("AI: NO MODEL")
            self.lbl_ai_probs.setText("Run train_counter.py first")
            return

        try:
            bundle = joblib.load(DEFAULT_MODEL_PATH)
            self._ai_model = bundle["model"]
            self._ai_labels = list(bundle.get("labels", []))
            self._ai_baseline = np.asarray(bundle["baseline_vec"], dtype=np.float32)
            self._ai_window = int(bundle.get("window_size", 40))
            self._ai_use_rssi = bool(bundle.get("use_rssi", True))
            self._ai_csi_buf = deque(maxlen=self._ai_window)
            self._ai_rssi_buf = deque(maxlen=self._ai_window)
            self._ai_ema_proba = None

            model_mac = bundle.get("tx_mac")
            if model_mac and self._locked_tx_mac is None:
                self._locked_tx_mac = str(model_mac).upper()

            acc = float(bundle.get("cross_session_accuracy", 0.0)) * 100.0
            mname = bundle.get("model_name", "ML")
            self.lbl_ai.setText("AI READY\nWaiting window...")
            self.lbl_ai.setStyleSheet(
                "background-color: #1e293b; color: #38bdf8; padding: 6px; border-radius: 7px;"
            )
            self.lbl_ai_probs.setText(f"{mname} ({acc:.1f}% cv acc)")
        except Exception as exc:
            self._ai_model = None
            self.lbl_ai.setText("AI LOAD ERROR")
            self.lbl_ai.setStyleSheet(
                "background-color: #7f1d1d; color: #fecaca; padding: 6px; border-radius: 7px;"
            )
            self.lbl_ai_probs.setText(str(exc)[:80])

    @staticmethod
    def _format_ai_label(label: str, conf_pct: float) -> tuple:
        mapping = {
            "0_empty": (f"EMPTY ROOM\n{conf_pct:.0f}%", "#16a34a"),
            "1_sitting": (f"1 PERSON — SITTING\n{conf_pct:.0f}%", "#ea580c"),
            "1_walking": (f"1 PERSON — WALKING\n{conf_pct:.0f}%", "#dc2626"),
            "2_people": (f"2 PEOPLE\n{conf_pct:.0f}%", "#7c3aed"),
            "3_people": (f"3 PEOPLE\n{conf_pct:.0f}%", "#7c3aed"),
        }
        return mapping.get(label, (f"{label.upper()}\n{conf_pct:.0f}%", "#2563eb"))

    def _run_ai_inference(self) -> Optional[str]:
        if self._ai_model is None or len(self._ai_csi_buf) < self._ai_window:
            return None

        base = self.detector.baseline_vec if self.detector.is_calibrated else self._ai_baseline
        if base is None:
            return None

        rssi_win = np.array(self._ai_rssi_buf, dtype=np.float32) if self._ai_use_rssi else None
        feat_vec, _ = extract_window_features(np.array(self._ai_csi_buf, dtype=np.float32), base, rssi_win)
        proba = np.asarray(self._ai_model.predict_proba(feat_vec.reshape(1, -1))[0], dtype=np.float32)

        if self._ai_ema_proba is None or self._ai_ema_proba.shape != proba.shape:
            self._ai_ema_proba = proba
        else:
            self._ai_ema_proba = 0.45 * proba + 0.55 * self._ai_ema_proba

        classes = list(getattr(self._ai_model, "classes_", self._ai_labels))
        best_idx = int(np.argmax(self._ai_ema_proba))
        best_label = str(classes[best_idx])
        best_conf = float(self._ai_ema_proba[best_idx]) * 100.0

        text, bg = self._format_ai_label(best_label, best_conf)
        self.lbl_ai.setText(text)
        self.lbl_ai.setStyleSheet(
            f"background-color: {bg}; color: white; padding: 6px; border-radius: 7px;"
        )

        prob_parts = [f"{c} {p*100:.0f}%" for c, p in zip(classes, self._ai_ema_proba)]
        self.lbl_ai_probs.setText(" | ".join(prob_parts))
        return best_label

    def _toggle_record(self) -> None:
        if self._rec_file is not None:
            self._stop_record()
            return
        self._rec_label = self.cmb_label.currentText()
        out_dir = REPO_ROOT / "datasets" / "raw"
        out_dir.mkdir(parents=True, exist_ok=True)
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        self._rec_path = out_dir / f"{self._rec_label}_{ts}.csv"
        self._rec_file = self._rec_path.open("w", newline="", encoding="utf-8")
        self._rec_writer = csv.writer(self._rec_file)
        self._rec_writer.writerow(["host_ts", "seq", "esp_ts_us", "mac", "rssi", "channel", "label", "amplitudes"])
        self._rec_frames = 0
        self.lbl_rec_info.setText(f"Recording -> {self._rec_path.name}")
        self.lbl_rec_info.setStyleSheet("color: #fbbf24;")
        self.btn_record.setText("Stop Record (0)")
        self.btn_record.setStyleSheet("background-color: #dc2626; color: white; font-weight: bold;")

    def _stop_record(self) -> None:
        if self._rec_file is not None:
            self._rec_file.close()
            self._rec_file = None
            self._rec_writer = None
            if self._rec_path is not None:
                self.lbl_rec_info.setText(f"Saved: {self._rec_path.name} ({self._rec_frames} frames)")
                self.lbl_rec_info.setStyleSheet("color: #4ade80;")
            self.btn_record.setText("Start CSV Record")
            self.btn_record.setStyleSheet("")

    def _poll_csi(self) -> None:
        if not self._sock:
            return
        updated = False
        for _ in range(25):
            try:
                data, _addr = self._sock.recvfrom(4096)
            except BlockingIOError:
                break
            except OSError:
                break

            line = data.decode("utf-8", errors="ignore").strip()
            parsed = parse_csi_line(line)
            if not parsed:
                continue

            seq, ts_us, mac, rssi, ch, amps = parsed
            mac_up = mac.upper()
            if self._locked_tx_mac is None:
                self._mac_counts[mac_up] += 1
                top_mac, top_cnt = self._mac_counts.most_common(1)[0]
                if top_cnt >= 30:
                    self._locked_tx_mac = top_mac
            if self._locked_tx_mac is not None and mac_up != self._locked_tx_mac:
                continue

            self._last_rssi = rssi
            self._pkt_count += 1

            if self._rec_writer is not None:
                self._rec_writer.writerow([
                    f"{time.time():.6f}", seq, ts_us, mac, rssi, ch, self._rec_label,
                    " ".join(f"{a:.2f}" for a in amps),
                ])
                self._rec_frames += 1

            norm_lltf = normalize_agc(extract_valid_lltf(amps))
            self._ai_csi_buf.append(norm_lltf)
            self._ai_rssi_buf.append(float(rssi))
            self._ai_step_cnt += 1
            if self._ai_step_cnt % 10 == 0:
                self._run_ai_inference()

            clean_vec, m_ratio, s_ratio, state = self.detector.process(amps)
            self.buffer.append(clean_vec)
            self.motion_buf.append(m_ratio)
            self.static_buf.append(s_ratio)
            self._last_state = state
            updated = True

        now = time.monotonic()
        if now - self._fps_t0 >= 1.0:
            hz = self._pkt_count / (now - self._fps_t0)
            tx_tag = f"TX ..{self._locked_tx_mac[-5:]}" if self._locked_tx_mac else "TX auto-locking..."
            self.lbl_stats.setText(f"{hz:.1f} Hz | RSSI {self._last_rssi} dBm\n{tx_tag}")
            self._pkt_count = 0
            self._fps_t0 = now
            if self._rec_file is not None:
                self.btn_record.setText(f"Stop Record ({self._rec_frames})")

        if not updated:
            return

        self.img.set_data(np.array(self.buffer).T)
        m_vals = list(self.motion_buf)
        s_vals = list(self.static_buf)
        self.motion_line.set_ydata(m_vals)
        self.static_line.set_ydata(s_vals)
        top = max(2.5, max(m_vals) * 1.2, max(s_vals) * 1.2)
        self.ax_det.set_ylim(0, top)
        self.canvas.draw_idle()

        if self._last_state == "CALIBRATING":
            pct = int(self.detector.calib_progress * 100)
            self.lbl_status.setText(f"CALIBRATING\nKeep room empty\n{pct}%")
            self.lbl_status.setStyleSheet("background-color: #f59e0b; color: white; padding: 8px; border-radius: 6px;")
        elif self._last_state == "MOTION":
            self.lbl_status.setText(f"MOTION DETECTED\nM {m_vals[-1]:.2f}x  |  S {s_vals[-1]:.2f}x")
            self.lbl_status.setStyleSheet("background-color: #dc2626; color: white; padding: 8px; border-radius: 6px;")
        elif self._last_state == "OCCUPIED (STATIC)":
            self.lbl_status.setText(f"OCCUPIED (STATIC)\nS {s_vals[-1]:.2f}x  |  M {m_vals[-1]:.2f}x")
            self.lbl_status.setStyleSheet("background-color: #ea580c; color: white; padding: 8px; border-radius: 6px;")
        else:
            self.lbl_status.setText(f"EMPTY\nM {m_vals[-1]:.2f}x  |  S {s_vals[-1]:.2f}x")
            self.lbl_status.setStyleSheet("background-color: #16a34a; color: white; padding: 8px; border-radius: 6px;")


class FleetOtaTab(QWidget):
    """Tab 2: Auto-discovered ESP32 Fleet Table + Local HTTP Pull OTA + Live Feedback."""

    http_log_signal = pyqtSignal(str)
    tx_mac_discovered = pyqtSignal(str)

    def __init__(self) -> None:
        super().__init__()
        self.devices: Dict[str, dict] = {}
        # dev_id -> {"expected_fw": str, "prev_uptime": int, "saw_success": bool}
        self.pending_ota_target: Dict[str, dict] = {}
        self.local_ip = get_local_ip()
        self.http_log_signal.connect(lambda m: self._log("OTA", m))
        self.http_server = LocalOtaHttpServer(
            OTA_BUILD_DIR, OTA_HTTP_PORT, log_callback=self.http_log_signal.emit
        )
        self.http_server.start()
        self._worker: Optional[CompileWorker] = None

        self._fb_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._fb_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._fb_sock.bind(("0.0.0.0", FLEET_FEEDBACK_PORT))
        self._fb_sock.setblocking(False)

        self._cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._cmd_sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        self.broadcast_ip = get_broadcast_ip(self.local_ip)

        self._build_ui()

        self._poll_timer = QTimer(self)
        self._poll_timer.timeout.connect(self._poll_fleet)
        self._poll_timer.start(250)

        self._disc_timer = QTimer(self)
        self._disc_timer.timeout.connect(self._send_discover)
        self._disc_timer.start(4000)
        self._send_discover()

    def _build_ui(self) -> None:
        layout = QVBoxLayout(self)

        # Info header
        info = QLabel(
            f"Local Fleet OTA Server: http://{self.local_ip}:{OTA_HTTP_PORT}  |  "
            f"Feedback UDP:{FLEET_FEEDBACK_PORT}  |  Command UDP:{FLEET_CMD_PORT}"
        )
        info.setFont(QFont("Consolas", 9, QFont.Bold))
        layout.addWidget(info)

        # Device table
        self.table = QTableWidget(0, 8)
        self.table.setHorizontalHeaderLabels([
            "Device ID", "Role", "MAC", "IP", "FW Version", "RSSI", "Status", "Last Seen"
        ])
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.setSelectionBehavior(QTableWidget.SelectRows)
        self.table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.table.itemSelectionChanged.connect(self._update_ota_summary)
        layout.addWidget(self.table, stretch=2)

        # Clear OTA summary bar (shows exact target + current -> new version)
        self.lbl_ota_summary = QLabel("Select a device row above to see exact OTA target & version.")
        self.lbl_ota_summary.setFont(QFont("Consolas", 10, QFont.Bold))
        self.lbl_ota_summary.setStyleSheet(
            "background-color: #111827; color: #38bdf8; padding: 7px 10px; "
            "border: 1px solid #1e293b; border-radius: 5px;"
        )
        layout.addWidget(self.lbl_ota_summary)

        # OTA controls
        ctrl = QHBoxLayout()
        ctrl.addWidget(QLabel("Target:"))
        self.cmb_target = QComboBox()
        self.cmb_target.addItems(["Selected Device", "ALL_RX", "ALL_TX"])
        self.cmb_target.currentIndexChanged.connect(self._update_ota_summary)
        ctrl.addWidget(self.cmb_target)

        ctrl.addWidget(QLabel("Firmware:"))
        self.cmb_fw = QComboBox()
        self.cmb_fw.addItems(["rx_node", "tx_node"])
        self.cmb_fw.currentIndexChanged.connect(self._update_ota_summary)
        ctrl.addWidget(self.cmb_fw)

        ctrl.addWidget(QLabel("OTA Token:"))
        self.ed_token = QLineEdit(read_default_ota_token())
        self.ed_token.setEchoMode(QLineEdit.Password)
        self.ed_token.setFixedWidth(140)
        ctrl.addWidget(self.ed_token)

        self.btn_ota = QPushButton("Compile + Push OTA")
        self.btn_ota.setStyleSheet(
            "background-color: #2563eb; color: white; font-weight: bold; padding: 6px 14px;"
        )
        self.btn_ota.clicked.connect(self._start_ota_pipeline)
        ctrl.addWidget(self.btn_ota)
        ctrl.addStretch(1)
        layout.addLayout(ctrl)

        # Colored feedback log
        self.log_box = QTextEdit()
        self.log_box.setReadOnly(True)
        self.log_box.setFont(QFont("Consolas", 9))
        layout.addWidget(self.log_box, stretch=2)

        self._log("INFO", "Fleet OTA Manager ready. Waiting for ESP32 heartbeats on UDP:5556...")

    def _send_discover(self) -> None:
        payload = b'{"cmd":"discover"}'
        targets = {self.broadcast_ip, "255.255.255.255"}
        for ip in targets:
            try:
                self._cmd_sock.sendto(payload, (ip, FLEET_CMD_PORT))
            except OSError:
                pass

    def _log(self, level: str, msg: str) -> None:
        ts = datetime.now().strftime("%H:%M:%S")
        colors = {
            "INFO": "#94a3b8",
            "OK": "#4ade80",
            "WARN": "#fbbf24",
            "ERR": "#f87171",
            "OTA": "#38bdf8",
        }
        color = colors.get(level, "#e2e8f0")
        self.log_box.append(f'<span style="color:{color}"><b>[{ts}] [{level}]</b> {msg}</span>')

    def _poll_fleet(self) -> None:
        now = time.time()
        changed = False

        while True:
            try:
                data, addr = self._fb_sock.recvfrom(2048)
            except BlockingIOError:
                break
            except OSError:
                break

            try:
                msg = json.loads(data.decode("utf-8", errors="ignore"))
            except json.JSONDecodeError:
                continue

            msg_type = msg.get("type")
            dev_id = msg.get("id", "UNKNOWN")

            if msg_type == "heartbeat":
                fw = msg.get("fw", "?")
                uptime = int(msg.get("uptime_s", 0))
                status = "ONLINE"
                if dev_id in self.pending_ota_target:
                    pend = self.pending_ota_target[dev_id]
                    rebooted = pend["saw_success"] or (uptime < pend["prev_uptime"])
                    if rebooted and fw == pend["expected_fw"]:
                        status = f"VERIFIED v{fw}"
                        self._log("OK", f"{dev_id} rebooted (uptime={uptime}s) and VERIFIED on v{fw}!")
                        del self.pending_ota_target[dev_id]
                    else:
                        status = f"WAITING OTA (v{fw})"

                self.devices[dev_id] = {
                    "id": dev_id,
                    "role": msg.get("role", "?").upper(),
                    "mac": msg.get("mac", "?"),
                    "ip": msg.get("ip", addr[0]),
                    "fw": fw,
                    "rssi": msg.get("rssi", 0),
                    "uptime_s": uptime,
                    "status": status,
                    "last_seen": now,
                }
                if self.devices[dev_id]["role"] == "TX":
                    self.tx_mac_discovered.emit(self.devices[dev_id]["mac"])
                changed = True

            elif msg_type == "ota_feedback":
                ev = msg.get("event", "")
                ver = msg.get("version", "")
                code = msg.get("code", 0)
                reason = msg.get("reason", "")

                if dev_id in self.devices:
                    self.devices[dev_id]["last_seen"] = now
                    if ev == "ota_start":
                        self.devices[dev_id]["status"] = f"UPDATING -> v{ver}"
                        self._log("OTA", f"{dev_id}: OTA started -> v{ver} ({reason})")
                    elif ev == "ota_success":
                        self.devices[dev_id]["status"] = f"REBOOTING -> v{ver}"
                        if dev_id in self.pending_ota_target:
                            self.pending_ota_target[dev_id]["saw_success"] = True
                        self._log("OK", f"{dev_id}: Flash OK ({reason}) — waiting for reboot heartbeat...")
                    elif ev == "ota_error":
                        self.devices[dev_id]["status"] = f"ERROR ({code})"
                        self._log("ERR", f"{dev_id}: OTA FAILED [code={code}] -> {reason}")
                        self.pending_ota_target.pop(dev_id, None)
                    changed = True

        # Mark stale devices OFFLINE (>15s without heartbeat)
        for dev in self.devices.values():
            age = now - dev["last_seen"]
            if age > 15.0 and not dev["status"].startswith(("UPDATING", "REBOOTING")):
                if dev["status"] != "OFFLINE":
                    dev["status"] = "OFFLINE"
                    changed = True

        if changed or self.devices:
            self._refresh_table(now)

    def _refresh_table(self, now: float) -> None:
        selected_id = self._get_selected_device_id()
        sorted_ids = sorted(self.devices.keys())
        self.table.setRowCount(len(sorted_ids))

        for row, dev_id in enumerate(sorted_ids):
            d = self.devices[dev_id]
            age_s = int(max(0, now - d["last_seen"]))
            vals = [
                d["id"],
                d["role"],
                d["mac"],
                d["ip"],
                f"v{d['fw']}",
                f"{d['rssi']} dBm",
                d["status"],
                f"{age_s}s ago",
            ]
            for col, text in enumerate(vals):
                item = QTableWidgetItem(text)
                if col == 6:
                    if "VERIFIED" in text or text == "ONLINE":
                        item.setForeground(QColor("#4ade80"))
                    elif "ERROR" in text or text == "OFFLINE":
                        item.setForeground(QColor("#f87171"))
                    else:
                        item.setForeground(QColor("#38bdf8"))
                self.table.setItem(row, col, item)
            if dev_id == selected_id:
                self.table.selectRow(row)

    def _get_selected_device_id(self) -> Optional[str]:
        rows = self.table.selectionModel().selectedRows()
        if not rows:
            return None
        item = self.table.item(rows[0].row(), 0)
        return item.text() if item else None

    def _update_ota_summary(self) -> None:
        fw_choice = self.cmb_fw.currentText()
        sketch_dir = RX_SKETCH_DIR if fw_choice == "rx_node" else TX_SKETCH_DIR
        new_ver = read_fw_version(sketch_dir)
        mode = self.cmb_target.currentText()

        if mode == "Selected Device":
            sel = self._get_selected_device_id()
            if sel and sel in self.devices:
                d = self.devices[sel]
                self.lbl_ota_summary.setText(
                    f"OTA Plan:  {sel} ({d['ip']}, current v{d['fw']})   -->   {fw_choice} (v{new_ver})"
                )
                return
            self.lbl_ota_summary.setText(
                f"OTA Plan:  Select a device row above   -->   {fw_choice} (v{new_ver})"
            )
        else:
            self.lbl_ota_summary.setText(
                f"OTA Plan:  {mode}   -->   {fw_choice} (v{new_ver})"
            )

    def _start_ota_pipeline(self) -> None:
        if self._worker is not None and self._worker.isRunning():
            return

        target_mode = self.cmb_target.currentText()
        fw_choice = self.cmb_fw.currentText()
        role = "rx" if fw_choice == "rx_node" else "tx"
        sketch_dir = RX_SKETCH_DIR if role == "rx" else TX_SKETCH_DIR

        if target_mode == "Selected Device":
            sel = self._get_selected_device_id()
            if not sel or sel not in self.devices:
                QMessageBox.warning(self, "No Target", "Select an online ESP32 row in the table first.")
                return
            self._target_ids = [sel]
        elif target_mode == "ALL_RX":
            self._target_ids = [k for k, v in self.devices.items() if v["role"] == "RX"]
            if not self._target_ids:
                self._target_ids = ["ALL_RX"]
        else:
            self._target_ids = [k for k, v in self.devices.items() if v["role"] == "TX"]
            if not self._target_ids:
                self._target_ids = ["ALL_TX"]

        self.btn_ota.setEnabled(False)
        self._worker = CompileWorker(role, sketch_dir)
        self._worker.log_line.connect(lambda m: self._log("INFO", m))
        self._worker.finished_ok.connect(self._on_compile_ok)
        self._worker.finished_err.connect(self._on_compile_err)
        self._worker.start()

    def _on_compile_err(self, err_msg: str) -> None:
        self.btn_ota.setEnabled(True)
        self._log("ERR", f"Compile failed: {err_msg}")

    def _on_compile_ok(self, role: str, rel_bin_path: str, fw_ver: str) -> None:
        self.btn_ota.setEnabled(True)
        url = f"http://{self.local_ip}:{OTA_HTTP_PORT}/{rel_bin_path}"
        token = self.ed_token.text().strip()
        self._log("OK", f"Compiled {role} v{fw_ver} -> serving at {url}")

        for dev_id in self._target_ids:
            if dev_id in ("ALL_RX", "ALL_TX"):
                payload = json.dumps({
                    "cmd": "ota",
                    "target": dev_id,
                    "token": token,
                    "url": url,
                    "version": fw_ver,
                }, separators=(",", ":")).encode("utf-8")
                for ip in {self.broadcast_ip, "255.255.255.255"}:
                    try:
                        self._cmd_sock.sendto(payload, (ip, FLEET_CMD_PORT))
                    except OSError:
                        pass
                self._log(
                    "OTA",
                    f"Broadcast OTA -> {dev_id} ({self.broadcast_ip}:{FLEET_CMD_PORT}) | {role}_node -> v{fw_ver}",
                )
                continue

            dev = self.devices.get(dev_id)
            if not dev:
                continue
            payload = json.dumps({
                "cmd": "ota",
                "target": dev_id,
                "token": token,
                "url": url,
                "version": fw_ver,
            }, separators=(",", ":")).encode("utf-8")

            self.pending_ota_target[dev_id] = {
                "expected_fw": fw_ver,
                "prev_uptime": dev.get("uptime_s", 0),
                "saw_success": False,
            }
            self._cmd_sock.sendto(payload, (dev["ip"], FLEET_CMD_PORT))
            self._log(
                "OTA",
                f"Sent OTA -> {dev_id} ({dev['ip']}:{FLEET_CMD_PORT}) | {role}_node v{dev['fw']} -> v{fw_ver}",
            )

    def shutdown(self) -> None:
        self._poll_timer.stop()
        self._disc_timer.stop()
        self.http_server.stop()
        self._fb_sock.close()
        self._cmd_sock.close()


class UsbFlashWorker(QThread):
    """Runs arduino-cli compile (optional) and upload over USB in background."""

    log_line = pyqtSignal(str)
    finished_done = pyqtSignal(bool, str)

    def __init__(self, sketch_dir: Path, port: str, skip_compile: bool, fqbn: str = DEFAULT_FQBN) -> None:
        super().__init__()
        self.sketch_dir = sketch_dir
        self.port = port
        self.skip_compile = skip_compile
        self.fqbn = fqbn

    def _run_step(self, cmd: list) -> bool:
        self.log_line.emit(f"[CMD] {' '.join(cmd)}")
        proc = subprocess.Popen(
            cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            encoding="utf-8",
            errors="replace",
        )
        assert proc.stdout is not None
        for line in proc.stdout:
            txt = line.rstrip()
            if txt:
                self.log_line.emit(txt)
        proc.wait()
        return proc.returncode == 0

    def run(self) -> None:
        try:
            if not self.skip_compile:
                ok = self._run_step(["arduino-cli", "compile", "--fqbn", self.fqbn, str(self.sketch_dir)])
                if not ok:
                    self.finished_done.emit(False, "Compile failed.")
                    return

            ok = self._run_step(["arduino-cli", "upload", "-p", self.port, "--fqbn", self.fqbn, str(self.sketch_dir)])
            if ok:
                self.finished_done.emit(True, f"Uploaded {self.sketch_dir.name} -> {self.port} successfully!")
            else:
                self.finished_done.emit(False, f"Upload to {self.port} failed.")
        except Exception as exc:
            self.finished_done.emit(False, str(exc))


class UsbFlasherTab(QWidget):
    """Tab 3: USB Firmware Flasher (arduino-cli) + Built-in Serial Monitor."""

    def __init__(self) -> None:
        super().__init__()
        self._ser = None
        self._flash_worker: Optional[UsbFlashWorker] = None

        self._build_ui()
        self.refresh_ports()

        self._ser_timer = QTimer(self)
        self._ser_timer.timeout.connect(self._poll_serial)

    def _build_ui(self) -> None:
        layout = QVBoxLayout(self)

        # Row 1: Flasher controls
        row1 = QHBoxLayout()
        row1.addWidget(QLabel("COM Port:"))
        self.cmb_port = QComboBox()
        self.cmb_port.setMinimumWidth(260)
        row1.addWidget(self.cmb_port)

        self.btn_refresh = QPushButton("Refresh Ports")
        self.btn_refresh.clicked.connect(self.refresh_ports)
        row1.addWidget(self.btn_refresh)

        row1.addSpacing(12)
        row1.addWidget(QLabel("Firmware:"))
        self.cmb_fw = QComboBox()
        self.cmb_fw.addItems(["tx_node", "rx_node"])
        row1.addWidget(self.cmb_fw)

        self.chk_skip = QCheckBox("Skip Compile")
        row1.addWidget(self.chk_skip)

        self.btn_flash = QPushButton("Flash ESP32 via USB")
        self.btn_flash.setStyleSheet(
            "background-color: #16a34a; color: white; font-weight: bold; padding: 6px 14px;"
        )
        self.btn_flash.clicked.connect(self._start_flash)
        row1.addWidget(self.btn_flash)
        row1.addStretch(1)
        layout.addLayout(row1)

        # Row 2: Serial monitor controls
        row2 = QHBoxLayout()
        row2.addWidget(QLabel("Baud:"))
        self.cmb_baud = QComboBox()
        self.cmb_baud.addItems(["921600", "115200"])
        row2.addWidget(self.cmb_baud)

        self.btn_serial = QPushButton("Connect Serial Monitor")
        self.btn_serial.clicked.connect(self._toggle_serial)
        row2.addWidget(self.btn_serial)

        self.btn_reset = QPushButton("Reset ESP32")
        self.btn_reset.clicked.connect(self._reset_board)
        row2.addWidget(self.btn_reset)

        self.btn_clear = QPushButton("Clear Output")
        self.btn_clear.clicked.connect(lambda: self.console.clear())
        row2.addWidget(self.btn_clear)
        row2.addStretch(1)
        layout.addLayout(row2)

        # Console output
        self.console = QTextEdit()
        self.console.setReadOnly(True)
        self.console.setFont(QFont("Consolas", 9))
        self.console.setStyleSheet("background-color: #0f172a; color: #e2e8f0;")
        layout.addWidget(self.console)

    def refresh_ports(self) -> None:
        self.cmb_port.clear()
        ports = list(list_ports.comports())
        for p in sorted(ports, key=lambda x: x.device):
            if "bluetooth" in (p.description or "").lower():
                continue
            self.cmb_port.addItem(f"{p.device} — {p.description}", p.device)
        if self.cmb_port.count() == 0:
            self.cmb_port.addItem("(No USB-UART COM port detected)", None)

    def _selected_port(self) -> Optional[str]:
        return self.cmb_port.currentData()

    def _append_log(self, text: str) -> None:
        self.console.append(text)

    def _start_flash(self) -> None:
        if self._flash_worker is not None and self._flash_worker.isRunning():
            return
        port = self._selected_port()
        if not port:
            QMessageBox.warning(self, "No COM Port", "Plug in an ESP32 and click 'Refresh Ports'.")
            return

        # Automatically release serial monitor before flashing
        self.disconnect_serial()

        sketch_dir = TX_SKETCH_DIR if self.cmb_fw.currentText() == "tx_node" else RX_SKETCH_DIR
        self.btn_flash.setEnabled(False)
        self._append_log(f"=== Flashing {sketch_dir.name} -> {port} ===")

        self._flash_worker = UsbFlashWorker(sketch_dir, port, self.chk_skip.isChecked())
        self._flash_worker.log_line.connect(self._append_log)
        self._flash_worker.finished_done.connect(self._on_flash_done)
        self._flash_worker.start()

    def _on_flash_done(self, ok: bool, msg: str) -> None:
        self.btn_flash.setEnabled(True)
        prefix = "[OK]" if ok else "[ERR]"
        self._append_log(f"{prefix} {msg}")
        if ok:
            self._append_log("[INFO] Tip: Click 'Connect Serial Monitor' to view boot logs & IP/MAC.")

    def _toggle_serial(self) -> None:
        if self._ser is not None:
            self.disconnect_serial()
        else:
            self._connect_serial()

    def _connect_serial(self) -> None:
        port = self._selected_port()
        if not port:
            QMessageBox.warning(self, "No COM Port", "Select a valid USB COM port first.")
            return
        baud = int(self.cmb_baud.currentText())
        try:
            self._ser = open_serial_clean(port, baud, timeout=0.02)
            self._ser_timer.start(40)
            self.btn_serial.setText(f"Disconnect ({port})")
            self.btn_serial.setStyleSheet("background-color: #dc2626; color: white; font-weight: bold;")
            self._append_log(f"[SERIAL] Connected to {port} @ {baud} baud")
        except Exception as exc:
            QMessageBox.critical(self, "Serial Error", f"Could not open {port}: {exc}")

    def disconnect_serial(self) -> None:
        self._ser_timer.stop()
        if self._ser is not None:
            try:
                self._ser.cancel_read()
            except Exception:
                pass
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None
            self._append_log("[SERIAL] Disconnected.")
        self.btn_serial.setText("Connect Serial Monitor")
        self.btn_serial.setStyleSheet("")

    def _reset_board(self) -> None:
        if self._ser is None or not self._ser.is_open:
            self._append_log("[WARN] Connect Serial Monitor first to reset via RTS.")
            return
        try:
            self._ser.rts = True
            time.sleep(0.08)
            self._ser.rts = False
            self._append_log("[SERIAL] Sent hardware reset pulse (RTS).")
        except Exception as exc:
            self._append_log(f"[ERR] Reset failed: {exc}")

    def _poll_serial(self) -> None:
        if self._ser is None or not self._ser.is_open:
            return
        for _ in range(30):
            try:
                if self._ser.in_waiting == 0:
                    break
                line = self._ser.readline().decode("utf-8", errors="replace").strip()
                if line:
                    self.console.append(line)
            except Exception as exc:
                self._append_log(f"[ERR] Serial read error: {exc}")
                self.disconnect_serial()
                break


class CsiStudioWindow(QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("ESP32 Wi-Fi CSI Studio — Live Presence, Fleet OTA & USB Flasher")
        self.resize(1220, 790)

        self.tabs = QTabWidget()
        self.live_tab = LiveCsiTab()
        self.ota_tab = FleetOtaTab()
        self.usb_tab = UsbFlasherTab()

        self.tabs.addTab(self.live_tab, "Live CSI")
        self.tabs.addTab(self.ota_tab, "Fleet OTA")
        self.tabs.addTab(self.usb_tab, "USB Flasher")
        self.setCentralWidget(self.tabs)

        self.ota_tab.tx_mac_discovered.connect(self.live_tab.set_tx_mac)

    def keyPressEvent(self, event):
        if event.key() == Qt.Key_C and self.tabs.currentWidget() is self.live_tab:
            self.live_tab.recalibrate()
        super().keyPressEvent(event)

    def closeEvent(self, event):
        self.live_tab.stop_udp()
        self.ota_tab.shutdown()
        self.usb_tab.disconnect_serial()
        super().closeEvent(event)


def main() -> None:
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    app.setStyleSheet(DARK_STYLESHEET)
    win = CsiStudioWindow()
    win.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
