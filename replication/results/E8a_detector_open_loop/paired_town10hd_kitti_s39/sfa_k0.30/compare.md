# SFA3D, paired comparison between modes

| mode | car det/frame | on vehicle | off vehicle | actors in window | actors detected | recall | mean score |
|---|---:|---:|---:|---:|---:|---:|---:|
| MATSENSE | 1.46 | 1.46 | 0.00 | 3.34 | 1.05 | 0.315 | 0.673 |
| RAW | 0.76 | 0.76 | 0.00 | 3.34 | 0.54 | 0.162 | 0.566 |
| SHUFFLED | 1.17 | 1.17 | 0.00 | 3.34 | 0.87 | 0.261 | 0.645 |
| SHUFFLED_LEVEL | 1.17 | 1.17 | 0.00 | 3.34 | 0.87 | 0.261 | 0.645 |
| UNIFORM | 1.38 | 1.35 | 0.03 | 3.34 | 0.97 | 0.289 | 0.659 |

| a vs b | Δ det/frame (p) | Δ on vehicle (p) | Δ actors detected (p, frames differing) | Δ best score (p, pairs) |
|---|---|---|---|---|
| MATSENSE vs RAW | +0.700 (2.75e-15) | +0.700 (2.75e-15) | +0.513 (7.31e-13, 60) | +0.1206 (2.39e-27, 501) |
| UNIFORM vs RAW | +0.620 (1.13e-13) | +0.587 (2.02e-13) | +0.427 (1.89e-10, 48) | +0.0992 (5.06e-25, 501) |
| MATSENSE vs UNIFORM | +0.080 (0.00729) | +0.113 (9.62e-05) | +0.087 (0.000789, 15) | +0.0214 (4.38e-15, 501) |
| MATSENSE vs SHUFFLED | +0.287 (3.56e-08) | +0.287 (3.56e-08) | +0.180 (1.31e-06, 25) | +0.0435 (5.19e-22, 501) |
| MATSENSE vs SHUFFLED_LEVEL | +0.287 (3.56e-08) | +0.287 (3.56e-08) | +0.180 (1.31e-06, 25) | +0.0436 (4.61e-22, 501) |
| SHUFFLED vs UNIFORM | -0.207 (4.74e-06) | -0.173 (4.37e-05) | -0.093 (0.00432, 18) | -0.0221 (3.17e-10, 501) |
