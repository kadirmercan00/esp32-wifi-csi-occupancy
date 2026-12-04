# ESP32 Wi-Fi CSI Occupancy & People Counter

> **Camera-free, privacy-preserving room presence and people counting using two \$3 ESP32-WROOM-32 boards and Wi-Fi Channel State Information (CSI).**

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![ESP-IDF](https://img.shields.io/badge/ESP--IDF-v5.x-red.svg)](https://docs.espressif.com/projects/esp-idf/)
[![Python](https://img.shields.io/badge/Python-3.10%2B-green.svg)](https://www.python.org/)
[![Status](https://img.shields.io/badge/Status-Active%20Development-orange.svg)]()

---

## Why This Project?

Can two inexpensive **ESP32-WROOM-32** modules reliably detect room occupancy and estimate people count using only Wi-Fi signal perturbations — without cameras, PIR blind spots, or expensive mmWave sensors?

This repository provides a complete, reproducible open-source pipeline to answer that question with **real hardware, real datasets, and honest benchmarks**:

- **ESP-IDF (C + FreeRTOS) Dedicated TX/RX Firmware:** Deterministic packet injection (50–100 Hz) and non-blocking CSI capture via `esp_wifi_set_csi_rx_cb`.
- **Real-Time Python DSP & Visualizer:** Live 52-subcarrier amplitude heatmap, noise filtering (Hampel + Butterworth), empty-room calibration, and motion/occupancy estimation.
- **Open Labeled CSI Dataset & Benchmarks:** Controlled indoor captures (0, 1, 2, 3 people; sitting vs. walking; LOS vs. NLOS) with transparent confusion matrices.
- **MQTT & Home Assistant Auto-Discovery:** Ready to plug directly into smart home and building automation workflows.

---

## System Architecture

```text
+-------------------+    802.11 Wi-Fi Packets     +-------------------+
|  ESP32-WROOM #1   | ~~~~~ (Room Channel) ~~~~~> |  ESP32-WROOM #2   |
|   [TX Node]       |   (Human body perturbs      |    [RX Node]      |
| ESP-IDF/FreeRTOS  |    amplitude & phase)       | ESP-IDF/FreeRTOS  |
+-------------------+                             +---------+---------+
                                                            | USB UART / UDP
                                                            v
                                                  +-------------------+
                                                  |  Host Engine (Py) |
                                                  | - Frame Parser    |
                                                  | - Hampel/Lowpass  |
                                                  | - Live Heatmap UI |
                                                  | - Occupancy / ML  |
                                                  +---------+---------+
                                                            |
                                                            v
                                                  +-------------------+
                                                  | MQTT / Home Asst. |
                                                  +-------------------+
```

---

## Hardware Requirements

- **2× ESP32-WROOM-32** development boards (TX and RX nodes)
- **2× USB cables** (TX can be powered by any 5V USB power bank or charger; RX connects to the host PC)
- Optional: 3D-printed stands to keep antenna orientation fixed during experiments

See [docs/hardware_setup.md](docs/hardware_setup.md) for recommended placement and antenna alignment.

---

## Repository Structure

```text
esp32-wifi-csi-occupancy/
├── firmware/
│   ├── tx_node/          # ESP-IDF FreeRTOS CSI transmitter (fixed-rate Wi-Fi packets)
│   └── rx_node/          # ESP-IDF FreeRTOS CSI receiver (non-blocking callback + UART stream)
├── host/
│   ├── csi_receiver.py   # Serial CSI frame parser & labeled CSV recorder
│   ├── live_heatmap.py   # Real-time subcarrier amplitude heatmap visualizer
│   ├── dsp/              # Filtering, phase sanitization, feature extraction
│   └── mqtt/             # MQTT & Home Assistant auto-discovery publisher
├── datasets/             # Labeled indoor CSI recordings & collection protocol
└── docs/                 # Hardware setup, calibration, and benchmark methodology
```

---

## Quick Start

### 1. Flash TX Node
```bash
cd firmware/tx_node
idf.py set-target esp32
idf.py build flash monitor
```

### 2. Flash RX Node
```bash
cd firmware/rx_node
idf.py set-target esp32
idf.py build flash monitor
```

### 3. Run Host Visualizer / Logger
```bash
cd host
pip install -r requirements.txt
python live_heatmap.py --port COM3 --baud 921600
```

---

## Roadmap

- [ ] **Week 1:** ESP-IDF TX/RX firmware bring-up & verified 50–100 Hz CSI capture
- [ ] **Week 2:** Lossless binary/CSV UART framing + real-time subcarrier amplitude heatmap
- [ ] **Week 3:** Hampel/Butterworth DSP pipeline + empty-room calibration + presence/motion detection
- [ ] **Week 4:** Controlled multi-person dataset (0/1/2/3 people) + ML classifier + benchmark table
- [ ] **Week 5:** MQTT + Home Assistant Auto-Discovery integration
- [ ] **Week 6:** `v1.0.0` release with demo GIFs, full accuracy report, and one-command setup

---

## License

This project is licensed under the MIT License — see the [LICENSE](LICENSE) file for details.
