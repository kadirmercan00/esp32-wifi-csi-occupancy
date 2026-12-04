# Indoor CSI Dataset Collection Protocol

To produce honest, reproducible occupancy and people-counting benchmarks, every capture follows a fixed protocol:

## Standard Scenarios
| Label | Description | Minimum Duration |
| :--- | :--- | :--- |
| `0_empty` | Completely empty room (baseline calibration) | 120 s |
| `1_sitting` | 1 person sitting still inside the Fresnel zone | 120 s |
| `1_walking` | 1 person walking naturally across the room | 120 s |
| `2_mixed` | 2 people present (sitting / moving) | 120 s |
| `3_mixed` | 3 people present (sitting / moving) | 120 s |

## Metadata Recorded Per Session
- Room dimensions (L × W × H in meters)
- Distance between TX and RX nodes (recommended: 2.5–4.0 m)
- Height above floor (recommended: 0.8–1.2 m)
- Line-of-sight (LOS) vs. Through-wall (NLOS)
