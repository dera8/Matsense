# SFA3D, paired comparison between modes

| mode | car det/frame | on vehicle | off vehicle | actors in window | actors detected | recall | mean score |
|---|---:|---:|---:|---:|---:|---:|---:|
| MATSENSE | 0.72 | 0.72 | 0.00 | 3.34 | 0.49 | 0.148 | 0.559 |
| RAW | 0.07 | 0.07 | 0.00 | 3.34 | 0.01 | 0.004 | 0.316 |
| SHUFFLED | 0.70 | 0.69 | 0.01 | 3.34 | 0.49 | 0.146 | 0.547 |
| SHUFFLED_LEVEL | 0.69 | 0.69 | 0.01 | 3.34 | 0.49 | 0.146 | 0.547 |
| UNIFORM | 0.65 | 0.65 | 0.00 | 3.34 | 0.43 | 0.128 | 0.573 |

| a vs b | Δ det/frame (p) | Δ on vehicle (p) | Δ actors detected (p, frames differing) | Δ best score (p, pairs) |
|---|---|---|---|---|
| MATSENSE vs RAW | +0.647 (3.77e-14) | +0.647 (3.77e-14) | +0.480 (1.14e-12, 59) | +0.0813 (8.39e-14, 501) |
| UNIFORM vs RAW | +0.580 (1.08e-12) | +0.580 (1.08e-12) | +0.413 (1.46e-10, 54) | +0.0719 (5.35e-12, 501) |
| MATSENSE vs UNIFORM | +0.067 (0.033) | +0.067 (0.033) | +0.067 (0.00753, 14) | +0.0093 (0.00456, 501) |
| MATSENSE vs SHUFFLED | +0.020 (0.602) | +0.027 (0.48) | +0.007 (0.819, 19) | +0.0028 (0.375, 501) |
| MATSENSE vs SHUFFLED_LEVEL | +0.027 (0.48) | +0.033 (0.369) | +0.007 (0.819, 19) | +0.0029 (0.368, 501) |
| SHUFFLED vs UNIFORM | +0.047 (0.127) | +0.040 (0.18) | +0.060 (0.0126, 13) | +0.0065 (0.0316, 501) |
