# SFA3D, paired comparison between modes

| mode | car det/frame | on vehicle | off vehicle | actors in window | actors detected | recall | mean score |
|---|---:|---:|---:|---:|---:|---:|---:|
| MATSENSE | 0.90 | 0.90 | 0.00 | 1.95 | 0.21 | 0.110 | 0.523 |
| RAW | 0.15 | 0.15 | 0.00 | 1.95 | 0.01 | 0.003 | 0.264 |
| SHUFFLED | 0.85 | 0.85 | 0.00 | 1.95 | 0.17 | 0.089 | 0.505 |
| SHUFFLED_LEVEL | 0.85 | 0.85 | 0.00 | 1.95 | 0.17 | 0.089 | 0.505 |
| UNIFORM | 0.83 | 0.83 | 0.00 | 1.95 | 0.17 | 0.089 | 0.517 |

| a vs b | Δ det/frame (p) | Δ on vehicle (p) | Δ actors detected (p, frames differing) | Δ best score (p, pairs) |
|---|---|---|---|---|
| MATSENSE vs RAW | +0.753 (2.73e-15) | +0.753 (2.73e-15) | +0.207 (2.68e-07, 31) | +0.0564 (8.54e-07, 292) |
| UNIFORM vs RAW | +0.687 (6.73e-14) | +0.687 (6.73e-14) | +0.167 (5.74e-06, 25) | +0.0452 (7.03e-06, 292) |
| MATSENSE vs UNIFORM | +0.067 (0.0184) | +0.067 (0.0184) | +0.040 (0.0143, 6) | +0.0112 (0.00158, 292) |
| MATSENSE vs SHUFFLED | +0.047 (0.162) | +0.047 (0.162) | +0.040 (0.0143, 6) | +0.0124 (0.00191, 292) |
| MATSENSE vs SHUFFLED_LEVEL | +0.047 (0.162) | +0.047 (0.162) | +0.040 (0.0143, 6) | +0.0124 (0.00191, 292) |
| SHUFFLED vs UNIFORM | +0.020 (0.513) | +0.020 (0.513) | +0.000 (1, 6) | -0.0011 (0.854, 292) |
