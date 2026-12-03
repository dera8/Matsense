# SFA3D, paired comparison between modes

| mode | car det/frame | on vehicle | off vehicle | actors in window | actors detected | recall | mean score |
|---|---:|---:|---:|---:|---:|---:|---:|
| MATSENSE | 0.67 | 0.67 | 0.01 | 2.04 | 0.21 | 0.105 | 0.533 |
| RAW | 0.10 | 0.09 | 0.01 | 2.04 | 0.01 | 0.003 | 0.244 |
| SHUFFLED | 0.53 | 0.53 | 0.00 | 2.04 | 0.15 | 0.072 | 0.538 |
| SHUFFLED_LEVEL | 0.53 | 0.53 | 0.00 | 2.04 | 0.15 | 0.072 | 0.538 |
| UNIFORM | 0.57 | 0.57 | 0.00 | 2.04 | 0.17 | 0.085 | 0.488 |

| a vs b | Δ det/frame (p) | Δ on vehicle (p) | Δ actors detected (p, frames differing) | Δ best score (p, pairs) |
|---|---|---|---|---|
| MATSENSE vs RAW | +0.573 (1.39e-13) | +0.580 (6.07e-14) | +0.207 (3.6e-07, 31) | +0.0549 (7.79e-07, 306) |
| UNIFORM vs RAW | +0.473 (1.58e-12) | +0.487 (2.3e-13) | +0.167 (3.44e-06, 26) | +0.0407 (7.87e-06, 306) |
| MATSENSE vs UNIFORM | +0.100 (0.00176) | +0.093 (0.00284) | +0.040 (0.0339, 8) | +0.0142 (0.000417, 306) |
| MATSENSE vs SHUFFLED | +0.147 (0.00039) | +0.140 (0.000609) | +0.067 (0.00753, 14) | +0.0171 (0.00285, 306) |
| MATSENSE vs SHUFFLED_LEVEL | +0.147 (0.00039) | +0.140 (0.000609) | +0.067 (0.00753, 14) | +0.0171 (0.00285, 306) |
| SHUFFLED vs UNIFORM | -0.047 (0.144) | -0.047 (0.144) | -0.027 (0.157, 8) | -0.0028 (0.682, 306) |
