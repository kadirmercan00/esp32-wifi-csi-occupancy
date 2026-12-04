"""Sequential ESP32 Firmware Flasher using arduino-cli.

Compiles and uploads TX and RX sketches one-by-one, automatically detecting
newly connected COM ports and capturing the TX node's MAC address after flash.
"""

import argparse
import json
import re
import subprocess
import sys
import time
from pathlib import Path
from typing import List, Optional, Set

import serial
from serial.tools import list_ports

REPO_ROOT = Path(__file__).resolve().parent.parent
TX_SKETCH = REPO_ROOT / "firmware" / "arduino" / "tx_node"
RX_SKETCH = REPO_ROOT / "firmware" / "arduino" / "rx_node"
DEFAULT_FQBN = "esp32:esp32:esp32"


def get_com_ports() -> List[dict]:
    """Return list of currently connected serial ports."""
    ports = []
    for p in list_ports.comports():
        ports.append({
            "device": p.device,
            "description": p.description or "",
            "hwid": p.hwid or "",
        })
    return sorted(ports, key=lambda x: x["device"])


def run_arduino_cli(args: List[str]) -> bool:
    cmd = ["arduino-cli"] + args
    print(f"\n[CMD] {' '.join(cmd)}")
    res = subprocess.run(cmd)
    return res.returncode == 0


def compile_sketch(sketch_dir: Path, fqbn: str) -> bool:
    print(f"\n=== Derleniyor: {sketch_dir.name} ({fqbn}) ===")
    return run_arduino_cli(["compile", "--fqbn", fqbn, str(sketch_dir)])


def upload_sketch(sketch_dir: Path, port: str, fqbn: str) -> bool:
    print(f"\n=== Yukleniyor: {sketch_dir.name} -> {port} ===")
    return run_arduino_cli(["upload", "-p", port, "--fqbn", fqbn, str(sketch_dir)])


def select_or_wait_port(label: str, used_ports: Optional[Set[str]] = None) -> str:
    used_ports = used_ports or set()

    while True:
        ports = get_com_ports()
        print(f"\n--- [{label}] icin ESP32 kartini USB'ye tak ---")
        if ports:
            print("Mevcut COM portlari:")
            for idx, p in enumerate(ports, 1):
                tag = " [onceki adimda kullanildi]" if p["device"] in used_ports else ""
                print(f"  {idx}) {p['device']} - {p['description']}{tag}")
            choice = input(
                "Port numarasi sec (1..N), port adi yaz (orn. COM5), veya yenilemek icin Enter'a bas: "
            ).strip()
            if choice == "":
                continue
            if choice.isdigit() and 1 <= int(choice) <= len(ports):
                return ports[int(choice) - 1]["device"]
            if choice.upper().startswith("COM") or choice.startswith("/dev/"):
                return choice.upper() if choice.upper().startswith("COM") else choice
            print("Gecersiz secim, tekrar deneyin.")
        else:
            input("Hic COM port bulunamadi. Karti taktiktan sonra Enter'a bas...")


def read_tx_mac(port: str, baud: int = 921600, timeout_s: float = 8.0) -> Optional[str]:
    """Read TX node serial output briefly to auto-capture its MAC address."""
    print(f"\n[INFO] {port} uzerinden TX MAC adresi okunuyor ({timeout_s:.0f}s)...")
    mac_re = re.compile(r"MAC=([0-9A-Fa-f:]{17})")
    try:
        ser = serial.Serial()
        ser.port = port
        ser.baudrate = baud
        ser.timeout = 0.5
        ser.dtr = False
        ser.rts = False
        ser.open()
        with ser:
            start = time.monotonic()
            while (time.monotonic() - start) < timeout_s:
                line = ser.readline().decode("utf-8", errors="ignore").strip()
                if not line:
                    continue
                m = mac_re.search(line)
                if m:
                    mac = m.group(1).upper()
                    print(f"[OK] TX MAC adresi yakalandi: {mac}")
                    return mac
    except serial.SerialException as exc:
        print(f"[WARN] Seri port acilamadi ({exc}), MAC manuel okunabilir.")
    return None


def main() -> None:
    parser = argparse.ArgumentParser(description="Sequential ESP32 Arduino-CLI Flasher")
    parser.add_argument("--fqbn", default=DEFAULT_FQBN, help=f"Board FQBN (default: {DEFAULT_FQBN})")
    parser.add_argument(
        "--only",
        choices=["both", "tx", "rx"],
        default="both",
        help="Flash both nodes sequentially, or only tx / rx",
    )
    parser.add_argument("--skip-compile", action="store_true", help="Skip compile step if already built")
    args = parser.parse_args()

    # 1. Pre-compile selected sketches before asking user to plug boards
    if not args.skip_compile:
        if args.only in ("both", "tx") and not compile_sketch(TX_SKETCH, args.fqbn):
            sys.exit("[HATA] tx_node derlenemedi.")
        if args.only in ("both", "rx") and not compile_sketch(RX_SKETCH, args.fqbn):
            sys.exit("[HATA] rx_node derlenemedi.")

    used_ports: Set[str] = set()
    tx_mac: Optional[str] = None
    rx_port: Optional[str] = None

    # 2. Flash TX node
    if args.only in ("both", "tx"):
        tx_port = select_or_wait_port("1. KART: TX NODE (Verici)")
        if not upload_sketch(TX_SKETCH, tx_port, args.fqbn):
            sys.exit("[HATA] tx_node yuklenemedi.")
        used_ports.add(tx_port)
        tx_mac = read_tx_mac(tx_port)

    # 3. Flash RX node
    if args.only in ("both", "rx"):
        print("\n[IPUCU] 1. karti (TX) cikarip 5V adaptore takabilir veya takili birakip 2. karti baska USB'ye takabilirsin.")
        rx_port = select_or_wait_port("2. KART: RX NODE (Alici)", used_ports=used_ports)
        if not upload_sketch(RX_SKETCH, rx_port, args.fqbn):
            sys.exit("[HATA] rx_node yuklenemedi.")

    # 4. Print next-step summary
    print("\n==========================================")
    print("  YUKLEME TAMAMLANDI!")
    print("==========================================")
    if tx_mac:
        print(f"  TX MAC  : {tx_mac}")
    if rx_port:
        print(f"  RX PORT : {rx_port}")
        mac_flag = f" --tx-mac {tx_mac}" if tx_mac else ""
        print("\nCanli CSI Heatmap baslatmak icin:")
        print(f"  cd host")
        print(f"  .\\.venv\\Scripts\\python.exe live_heatmap.py --port {rx_port}{mac_flag}")
    print("==========================================\n")


if __name__ == "__main__":
    main()
