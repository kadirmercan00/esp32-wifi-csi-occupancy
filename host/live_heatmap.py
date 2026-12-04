"""Real-time ESP32 Wi-Fi CSI Heatmap & Hybrid Presence Detector (UDP + USB Serial)."""

import argparse
import socket
import sys
from collections import deque
from typing import Callable, Optional

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation
from serial.tools import list_ports

from csi_receiver import open_serial_clean, parse_csi_line
from dsp.csi_dsp import PresenceDetector


def find_esp_usb_port() -> Optional[str]:
    """Return the first ESP32 USB-UART port (ignoring Bluetooth), or None."""
    ports = list(list_ports.comports())
    for p in ports:
        desc = (p.description or "").lower()
        if "bluetooth" in desc:
            continue
        if any(k in desc for k in ("cp210", "ch340", "ch910", "usb", "uart", "ftdi")):
            return p.device
    return None


def make_udp_reader(udp_port: int):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", udp_port))
    sock.setblocking(False)
    print(f"[INFO] Listening for wireless ESP32 CSI packets on UDP 0.0.0.0:{udp_port}")

    def read_lines(max_lines: int = 20):
        lines = []
        for _ in range(max_lines):
            try:
                data, _addr = sock.recvfrom(4096)
                txt = data.decode("utf-8", errors="ignore").strip()
                if txt:
                    lines.append(txt)
            except BlockingIOError:
                break
        return lines

    def close():
        sock.close()

    return read_lines, close, f"UDP:{udp_port}"


def make_serial_reader(port: str, baud: int):
    ser = open_serial_clean(port, baud, timeout=0.05)
    print(f"[INFO] Listening for ESP32 CSI packets on Serial {port} @ {baud} baud")

    def read_lines(max_lines: int = 20):
        lines = []
        for _ in range(max_lines):
            if ser.in_waiting == 0:
                break
            line = ser.readline().decode("utf-8", errors="ignore").strip()
            if line:
                lines.append(line)
        return lines

    def close():
        if ser.is_open:
            try:
                ser.cancel_read()
            except Exception:
                pass
            ser.close()

    return read_lines, close, port


def run_heatmap(
    read_lines: Callable[[int], list],
    close_source: Callable[[], None],
    source_label: str,
    window_frames: int,
    tx_mac: Optional[str],
) -> None:
    n_subcarriers = 52
    detector = PresenceDetector(window_size=25, calib_frames=120, motion_mult=3.2, static_mult=6.5)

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
    ax_map.set_title(
        f"ESP32 Wi-Fi CSI [{source_label}] — AGC-Normalized 52 Subcarriers (Press 'c' to Re-Calibrate)"
    )
    ax_map.set_ylabel("Active Subcarrier (0..51)")
    fig.colorbar(img, ax=ax_map, label="Normalized Amplitude")

    status_badge = ax_map.text(
        0.015,
        0.91,
        "WAITING FOR CSI PACKETS...",
        transform=ax_map.transAxes,
        fontsize=12,
        fontweight="bold",
        color="white",
        bbox=dict(boxstyle="round,pad=0.35", facecolor="#64748b", edgecolor="none", alpha=0.92),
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

    last_state = "WAITING"

    def update(_frame):
        nonlocal last_state
        for line in read_lines(20):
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

        if last_state == "WAITING":
            status_badge.set_text(f"WAITING FOR CSI PACKETS ON {source_label}...")
            status_badge.get_bbox_patch().set_facecolor("#64748b")
        elif last_state == "CALIBRATING":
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
        close_source()

    fig.canvas.mpl_connect("close_event", on_close)

    try:
        plt.tight_layout()
        plt.show()
    finally:
        close_source()


def main() -> None:
    parser = argparse.ArgumentParser(description="Live Wi-Fi CSI Heatmap & Hybrid Presence Detector")
    parser.add_argument("--udp", type=int, default=None, help="Listen wirelessly on UDP port (e.g. 5555)")
    parser.add_argument("--port", default=None, help="Serial port (e.g. COM14)")
    parser.add_argument("--baud", type=int, default=921600, help="UART baud rate")
    parser.add_argument("--window", type=int, default=150, help="Number of frames shown on X axis")
    parser.add_argument("--tx-mac", default=None, help="Optional TX MAC filter")
    args = parser.parse_args()

    if args.udp is not None:
        reader, closer, label = make_udp_reader(args.udp)
    elif args.port is not None:
        reader, closer, label = make_serial_reader(args.port, args.baud)
    else:
        # Default to Wireless UDP 5555 if no ESP32 USB port is plugged in
        usb_port = find_esp_usb_port()
        if usb_port:
            reader, closer, label = make_serial_reader(usb_port, args.baud)
        else:
            reader, closer, label = make_udp_reader(5555)

    run_heatmap(reader, closer, label, args.window, args.tx_mac)


if __name__ == "__main__":
    main()
