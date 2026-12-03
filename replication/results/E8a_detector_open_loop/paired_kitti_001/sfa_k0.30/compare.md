# SFA3D, paired comparison between modes

| mode | car det/frame | on vehicle | off vehicle | actors in window | actors detected | recall | mean score |
|---|---:|---:|---:|---:|---:|---:|---:|
| MATSENSE | 1.04 | 1.03 | 0.01 | 4.31 | 1.03 | 0.240 | 0.615 |
| RAW | 0.45 | 0.45 | 0.01 | 4.31 | 0.45 | 0.104 | 0.575 |
| SHUFFLED | 0.71 | 0.71 | 0.01 | 4.31 | 0.71 | 0.164 | 0.605 |
| SHUFFLED_LEVEL | 0.71 | 0.71 | 0.01 | 4.31 | 0.71 | 0.164 | 0.605 |
| UNIFORM | 0.74 | 0.72 | 0.02 | 4.31 | 0.72 | 0.167 | 0.602 |

| a vs b | Δ det/frame (p) | Δ on vehicle (p) | Δ actors detected (p, frames differing) | Δ best score (p, pairs) |
|---|---|---|---|---|
| MATSENSE vs RAW | +0.587 (1.69e-14) | +0.587 (1.69e-14) | +0.587 (1.69e-14, 75) | +0.0878 (1.08e-24, 646) |
| UNIFORM vs RAW | +0.287 (1.52e-08) | +0.273 (4.01e-08) | +0.273 (4.01e-08, 40) | +0.0410 (8.78e-15, 646) |
| MATSENSE vs UNIFORM | +0.300 (1.66e-08) | +0.313 (3.81e-09) | +0.313 (3.81e-09, 48) | +0.0469 (2e-20, 646) |
| MATSENSE vs SHUFFLED | +0.327 (2.74e-09) | +0.327 (2.74e-09) | +0.327 (2.74e-09, 49) | +0.0483 (4.08e-20, 646) |
| MATSENSE vs SHUFFLED_LEVEL | +0.327 (2.74e-09) | +0.327 (2.74e-09) | +0.327 (2.74e-09, 49) | +0.0483 (4.08e-20, 646) |
| SHUFFLED vs UNIFORM | -0.027 (0.414) | -0.013 (0.67) | -0.013 (0.67, 19) | -0.0014 (0.694, 646) |
