"""Real-time ESP32 Wi-Fi CSI AGC-normalized heatmap & hybrid Motion + Static Presence detector."""

import argparse
import sys
from collections import deque
from typing import Optional

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation
from serial.tools import list_ports

from csi_receiver import open_serial_clean, parse_csi_line
from dsp.csi_dsp import PresenceDetector


def auto_detect_port() -> str:
    """Auto-detect the first ESP32 USB-UART port (CP210x / CH340 / FTDI)."""
    ports = list(list_ports.comports())
    if not ports:
        sys.exit("[ERR] No COM port found. Plug in the RX ESP32 and retry.")
    for p in ports:
        desc = (p.description or "").lower()
        if any(k in desc for k in ("cp210", "ch340", "ch910", "usb", "uart", "ftdi")):
            print(f"[INFO] Auto-selected RX port: {p.device} ({p.description})")
            return p.device
    print(f"[INFO] Auto-selected port: {ports[0].device} ({ports[0].description})")
    return ports[0].device


def run_heatmap(port: str, baud: int, window_frames: int, tx_mac: Optional[str]) -> None:
    ser = open_serial_clean(port, baud, timeout=0.05)
    n_subcarriers = 52
    detector = PresenceDetector(window_size=25, calib_frames=120, motion_mult=3.2, static_mult=4.0)

    buffer = deque(
        [np.zeros(n_subcarriers, dtype=np.float32) for _ in range(window_frames)],
        maxlen=window_frames,
    )
    motion_buf = deque([0.0] * window_frames, maxlen=window_frames)
    static_buf = deque([0.0] * window_frames, maxlen=window_frames)

    fig, (ax_map, ax_det) = plt.subplots(
        2, 1, figsize=(11.5, 6.8), gridspec_kw={"height_ratios": [3, 1.4]}, sharex=True
    )
    img = ax_map.imshow(
        np.array(buffer).T,
        aspect="auto",
        origin="lower",
        cmap="viridis",
        vmin=0.0,
        vmax=0.28,
    )
    ax_map.set_title("ESP32 Wi-Fi CSI — AGC-Normalized 52 Subcarriers (Press 'c' to Re-Calibrate Empty Room)")
    ax_map.set_ylabel("Active Subcarrier (0..51)")
    fig.colorbar(img, ax=ax_map, label="Normalized Amplitude")

    status_badge = ax_map.text(
        0.015,
        0.91,
        "CALIBRATING (Keep empty ~3s)...",
        transform=ax_map.transAxes,
        fontsize=12,
        fontweight="bold",
        color="white",
        bbox=dict(boxstyle="round,pad=0.35", facecolor="#f59e0b", edgecolor="none", alpha=0.92),
    )

    x_axis = range(window_frames)
    (motion_line,) = ax_det.plot(x_axis, list(motion_buf), color="#2563eb", lw=1.9, label="Motion Energy (ratio)")
    (static_line,) = ax_det.plot(x_axis, list(static_buf), color="#f97316", lw=1.9, label="Static Shift (ratio)")
    ax_det.axhline(1.0, color="#ef4444", ls="--", lw=1.4, label="Trigger Threshold (1.0)")
    ax_det.set_ylim(0, 3.0)
    ax_det.set_xlabel("Frame History (Time)")
    ax_det.set_ylabel("Threshold Ratio")
    ax_det.grid(True, alpha=0.3)
    ax_det.legend(loc="upper left", ncol=3, fontsize=9)

    def on_key(event):
        if event.key == "c":
            detector.reset_calibration()
            print("[INFO] Re-calibrating empty-room baseline (~3s)...")

    fig.canvas.mpl_connect("key_press_event", on_key)

    last_state = "CALIBRATING"

    def update(_frame):
        nonlocal last_state
        for _ in range(15):
            if ser.in_waiting == 0:
                break
            line = ser.readline().decode("utf-8", errors="ignore").strip()
            parsed = parse_csi_line(line)
            if not parsed:
                continue
            _, _, mac, _, _, amps = parsed
            if tx_mac and mac.upper() != tx_mac.upper():
                continue

            clean_vec, m_ratio, s_ratio, state = detector.process(amps)
            buffer.append(clean_vec)
            motion_buf.append(m_ratio)
            static_buf.append(s_ratio)
            last_state = state

        img.set_data(np.array(buffer).T)
        m_vals = list(motion_buf)
        s_vals = list(static_buf)
        motion_line.set_ydata(m_vals)
        static_line.set_ydata(s_vals)

        top = max(2.5, max(m_vals) * 1.2, max(s_vals) * 1.2)
        ax_det.set_ylim(0, top)

        if last_state == "CALIBRATING":
            pct = int(detector.calib_progress * 100)
            status_badge.set_text(f"CALIBRATING EMPTY BASELINE: {pct}%")
            status_badge.get_bbox_patch().set_facecolor("#f59e0b")
        elif last_state == "MOTION":
            status_badge.set_text(f"MOTION DETECTED  (M={m_vals[-1]:.2f}x | S={s_vals[-1]:.2f}x)")
            status_badge.get_bbox_patch().set_facecolor("#dc2626")
        elif last_state == "OCCUPIED (STATIC)":
            status_badge.set_text(f"OCCUPIED — STATIC PRESENCE  (S={s_vals[-1]:.2f}x | M={m_vals[-1]:.2f}x)")
            status_badge.get_bbox_patch().set_facecolor("#ea580c")
        else:
            status_badge.set_text(f"EMPTY  (M={m_vals[-1]:.2f}x | S={s_vals[-1]:.2f}x)")
            status_badge.get_bbox_patch().set_facecolor("#16a34a")

        return (img, motion_line, static_line, status_badge)

    ani = FuncAnimation(fig, update, interval=50, blit=False, cache_frame_data=False)

    def on_close(_event):
        if ani.event_source is not None:
            ani.event_source.stop()
        if ser.is_open:
            try:
                ser.cancel_read()
            except Exception:
                pass
            ser.close()

    fig.canvas.mpl_connect("close_event", on_close)

    try:
        plt.tight_layout()
        plt.show()
    finally:
        if ser.is_open:
            ser.close()


def main() -> None:
    parser = argparse.ArgumentParser(description="Live Wi-Fi CSI Heatmap & Hybrid Presence Detector")
    parser.add_argument("--port", default=None, help="Serial port (auto-detects if omitted)")
    parser.add_argument("--baud", type=int, default=921600, help="UART baud rate")
    parser.add_argument("--window", type=int, default=150, help="Number of frames shown on X axis")
    parser.add_argument("--tx-mac", default=None, help="Optional TX MAC filter")
    args = parser.parse_args()

    port = args.port or auto_detect_port()
    run_heatmap(port, args.baud, args.window, args.tx_mac)


if __name__ == "__main__":
    main()
