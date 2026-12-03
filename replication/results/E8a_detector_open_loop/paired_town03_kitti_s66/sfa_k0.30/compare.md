# SFA3D, paired comparison between modes

| mode | car det/frame | on vehicle | off vehicle | actors in window | actors detected | recall | mean score |
|---|---:|---:|---:|---:|---:|---:|---:|
| MATSENSE | 0.29 | 0.27 | 0.03 | 1.55 | 0.25 | 0.164 | 0.581 |
| RAW | 0.07 | 0.06 | 0.01 | 1.55 | 0.05 | 0.030 | 0.678 |
| SHUFFLED | 0.21 | 0.18 | 0.03 | 1.55 | 0.17 | 0.108 | 0.595 |
| SHUFFLED_LEVEL | 0.21 | 0.18 | 0.03 | 1.55 | 0.17 | 0.108 | 0.595 |
| UNIFORM | 0.25 | 0.19 | 0.05 | 1.55 | 0.18 | 0.116 | 0.571 |

| a vs b | Δ det/frame (p) | Δ on vehicle (p) | Δ actors detected (p, frames differing) | Δ best score (p, pairs) |
|---|---|---|---|---|
| MATSENSE vs RAW | +0.227 (7.01e-07) | +0.207 (1.87e-06) | +0.207 (1.87e-06, 26) | +0.0747 (8.39e-08, 232) |
| UNIFORM vs RAW | +0.180 (8.94e-07) | +0.133 (2.01e-05) | +0.133 (2.01e-05, 19) | +0.0460 (6.28e-06, 232) |
| MATSENSE vs UNIFORM | +0.047 (0.0707) | +0.073 (0.000911) | +0.073 (0.000911, 11) | +0.0287 (1.53e-06, 232) |
| MATSENSE vs SHUFFLED | +0.087 (0.00286) | +0.087 (0.000789) | +0.087 (0.000789, 15) | +0.0310 (4.89e-05, 232) |
| MATSENSE vs SHUFFLED_LEVEL | +0.087 (0.00286) | +0.087 (0.000789) | +0.087 (0.000789, 15) | +0.0310 (4.89e-05, 232) |
| SHUFFLED vs UNIFORM | -0.040 (0.0339) | -0.013 (0.317) | -0.013 (0.317, 4) | -0.0023 (0.362, 232) |
