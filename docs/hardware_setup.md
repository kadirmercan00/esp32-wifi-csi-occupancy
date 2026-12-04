# Hardware Setup Guide

## Bill of Materials
- **TX Node:** 1× ESP32-WROOM-32 DevKit (powered via any 5V USB charger/power bank)
- **RX Node:** 1× ESP32-WROOM-32 DevKit (connected to host PC via USB-UART at 921600 baud)

## Placement Guidelines
1. Place **TX** and **RX** at the same height (~1.0 m above the floor), facing each other across the target area (2.5–4.0 m apart).
2. Keep both PCB antennas in the **same polarization** (both vertical) and avoid touching metal surfaces.
3. Note the **TX MAC address** printed at boot on the TX monitor, and pass `--tx-mac` to `host/csi_receiver.py` or `host/live_heatmap.py` to filter out neighboring Wi-Fi traffic on Channel 11.
