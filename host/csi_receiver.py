"""Serial CSI frame parser and labeled CSV dataset logger."""

import argparse
import csv
import time
from pathlib import Path
from typing import Optional, Tuple

import numpy as np
import serial


def parse_csi_line(line: str) -> Optional[Tuple[int, int, str, int, int, np.ndarray]]:
    """Parse a CSI_DATA line from rx_node into (seq, ts_us, mac, rssi, ch, amplitudes)."""
    if not line.startswith("CSI_DATA,"):
        return None
    try:
        header_part, array_part = line.split('"[', 1)
        fields = header_part.strip(",").split(",")
        seq = int(fields[1])
        ts_us = int(fields[2])
        mac = fields[3]
        rssi = int(fields[4])
        channel = int(fields[5])

        raw_str = array_part.split(']"', 1)[0]
        raw_vals = np.fromstring(raw_str, dtype=np.int16, sep=",")
        if raw_vals.size < 2 or raw_vals.size % 2 != 0:
            return None

        # ESP32 CSI stores interleaved (imag, real) pairs per subcarrier
        imag = raw_vals[0::2].astype(np.float32)
        real = raw_vals[1::2].astype(np.float32)
        amplitudes = np.sqrt(real**2 + imag**2)
        return seq, ts_us, mac, rssi, channel, amplitudes
    except (ValueError, IndexError):
        return None


def open_serial_clean(port: str, baud: int, timeout: float = 1.0) -> serial.Serial:
    """Open serial port cleanly for Windows CP210x/CH340 ESP32 boards."""
    ser = serial.Serial(port, baud, timeout=timeout)
    ser.dtr = False
    ser.rts = False
    return ser


def record_session(port: str, baud: int, duration_s: int, label: str, out_path: Path, tx_mac: Optional[str]) -> None:
    out_path.parent.mkdir(parents=True, exist_ok=True)
    print(f"[CSI] Opening {port} @ {baud} baud | label='{label}' | duration={duration_s}s")

    with open_serial_clean(port, baud, timeout=1.0) as ser, out_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["host_ts", "seq", "esp_ts_us", "mac", "rssi", "channel", "label", "amplitudes"])

        start = time.monotonic()
        count = 0
        while (time.monotonic() - start) < duration_s:
            raw_line = ser.readline().decode("utf-8", errors="ignore").strip()
            parsed = parse_csi_line(raw_line)
            if not parsed:
                continue

            seq, ts_us, mac, rssi, ch, amps = parsed
            if tx_mac and mac.upper() != tx_mac.upper():
                continue

            writer.writerow([
                f"{time.time():.6f}",
                seq,
                ts_us,
                mac,
                rssi,
                ch,
                label,
                " ".join(f"{a:.2f}" for a in amps),
            ])
            count += 1
            if count % 50 == 0:
                print(f"[CSI] Captured {count} frames (RSSI={rssi} dBm, subcarriers={amps.size})")

    print(f"[CSI] Saved {count} frames -> {out_path}")


def main() -> None:
    parser = argparse.ArgumentParser(description="ESP32 Wi-Fi CSI Serial Logger")
    parser.add_argument("--port", required=True, help="Serial port (e.g. COM3 or /dev/ttyUSB0)")
    parser.add_argument("--baud", type=int, default=921600, help="UART baud rate")
    parser.add_argument("--duration", type=int, default=60, help="Recording duration in seconds")
    parser.add_argument("--label", default="empty", help="Ground-truth label (e.g. empty, 1_sitting, 1_walking)")
    parser.add_argument("--tx-mac", default=None, help="Optional TX MAC address filter (AA:BB:CC:DD:EE:FF)")
    parser.add_argument("--out", default="../datasets/raw/capture.csv", help="Output CSV path")
    args = parser.parse_args()

    record_session(args.port, args.baud, args.duration, args.label, Path(args.out), args.tx_mac)


if __name__ == "__main__":
    main()
