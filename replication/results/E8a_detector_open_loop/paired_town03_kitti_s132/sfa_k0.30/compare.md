# SFA3D, paired comparison between modes

| mode | car det/frame | on vehicle | off vehicle | actors in window | actors detected | recall | mean score |
|---|---:|---:|---:|---:|---:|---:|---:|
| MATSENSE | 0.57 | 0.56 | 0.01 | 1.71 | 0.56 | 0.327 | 0.622 |
| RAW | 0.20 | 0.18 | 0.02 | 1.71 | 0.18 | 0.105 | 0.713 |
| SHUFFLED | 0.47 | 0.46 | 0.01 | 1.71 | 0.46 | 0.268 | 0.623 |
| SHUFFLED_LEVEL | 0.47 | 0.46 | 0.01 | 1.71 | 0.46 | 0.268 | 0.623 |
| UNIFORM | 0.45 | 0.42 | 0.03 | 1.71 | 0.42 | 0.245 | 0.586 |

| a vs b | Δ det/frame (p) | Δ on vehicle (p) | Δ actors detected (p, frames differing) | Δ best score (p, pairs) |
|---|---|---|---|---|
| MATSENSE vs RAW | +0.373 (1.88e-08) | +0.380 (1.22e-08) | +0.380 (1.22e-08, 40) | +0.1284 (4.19e-15, 257) |
| UNIFORM vs RAW | +0.247 (4e-07) | +0.240 (3.26e-07) | +0.240 (3.26e-07, 30) | +0.0687 (1.34e-11, 257) |
| MATSENSE vs UNIFORM | +0.127 (0.000264) | +0.140 (2.86e-05) | +0.140 (2.86e-05, 19) | +0.0597 (7.43e-13, 257) |
| MATSENSE vs SHUFFLED | +0.100 (0.000629) | +0.100 (0.000629) | +0.100 (0.000629, 13) | +0.0360 (2.84e-09, 257) |
| MATSENSE vs SHUFFLED_LEVEL | +0.100 (0.000629) | +0.100 (0.000629) | +0.100 (0.000629, 13) | +0.0360 (2.77e-09, 257) |
| SHUFFLED vs UNIFORM | +0.027 (0.157) | +0.040 (0.0143) | +0.040 (0.0143, 6) | +0.0237 (1.09e-09, 257) |
