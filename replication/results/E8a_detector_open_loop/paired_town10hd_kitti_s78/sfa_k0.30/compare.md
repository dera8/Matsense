# SFA3D, paired comparison between modes

| mode | car det/frame | on vehicle | off vehicle | actors in window | actors detected | recall | mean score |
|---|---:|---:|---:|---:|---:|---:|---:|
| MATSENSE | 1.47 | 1.46 | 0.01 | 2.04 | 0.65 | 0.320 | 0.620 |
| RAW | 0.69 | 0.69 | 0.00 | 2.04 | 0.20 | 0.098 | 0.575 |
| SHUFFLED | 1.19 | 1.18 | 0.01 | 2.04 | 0.46 | 0.225 | 0.568 |
| SHUFFLED_LEVEL | 1.19 | 1.18 | 0.01 | 2.04 | 0.46 | 0.225 | 0.567 |
| UNIFORM | 1.35 | 1.33 | 0.02 | 2.04 | 0.57 | 0.278 | 0.555 |

| a vs b | Δ det/frame (p) | Δ on vehicle (p) | Δ actors detected (p, frames differing) | Δ best score (p, pairs) |
|---|---|---|---|---|
| MATSENSE vs RAW | +0.780 (5.19e-16) | +0.773 (4.63e-16) | +0.453 (9.37e-13, 58) | +0.1421 (1.03e-17, 306) |
| UNIFORM vs RAW | +0.667 (4.27e-15) | +0.647 (9.26e-15) | +0.367 (1.17e-11, 50) | +0.0979 (1.5e-15, 306) |
| MATSENSE vs UNIFORM | +0.113 (0.00166) | +0.127 (0.000288) | +0.087 (0.003, 13) | +0.0442 (2.05e-14, 306) |
| MATSENSE vs SHUFFLED | +0.280 (7.86e-09) | +0.280 (7.86e-09) | +0.193 (4.7e-07, 27) | +0.0704 (5.85e-17, 306) |
| MATSENSE vs SHUFFLED_LEVEL | +0.280 (7.86e-09) | +0.280 (7.86e-09) | +0.193 (4.7e-07, 27) | +0.0705 (5.68e-17, 306) |
| SHUFFLED vs UNIFORM | -0.167 (7.12e-06) | -0.153 (1.95e-05) | -0.107 (0.000162, 18) | -0.0262 (2.35e-10, 306) |
