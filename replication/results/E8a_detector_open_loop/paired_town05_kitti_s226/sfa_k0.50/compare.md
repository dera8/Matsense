# SFA3D, paired comparison between modes

| mode | car det/frame | on vehicle | off vehicle | actors in window | actors detected | recall | mean score |
|---|---:|---:|---:|---:|---:|---:|---:|
| MATSENSE | 0.49 | 0.48 | 0.01 | 2.05 | 0.39 | 0.188 | 0.614 |
| RAW | 0.03 | 0.03 | 0.01 | 2.05 | 0.03 | 0.013 | 0.390 |
| SHUFFLED | 0.51 | 0.49 | 0.01 | 2.05 | 0.40 | 0.195 | 0.588 |
| SHUFFLED_LEVEL | 0.51 | 0.49 | 0.01 | 2.05 | 0.40 | 0.195 | 0.588 |
| UNIFORM | 0.54 | 0.51 | 0.03 | 2.05 | 0.37 | 0.179 | 0.573 |

| a vs b | Δ det/frame (p) | Δ on vehicle (p) | Δ actors detected (p, frames differing) | Δ best score (p, pairs) |
|---|---|---|---|---|
| MATSENSE vs RAW | +0.460 (5.53e-11) | +0.453 (8.79e-11) | +0.360 (7.55e-12, 53) | +0.1106 (3.79e-11, 308) |
| UNIFORM vs RAW | +0.507 (1.44e-10) | +0.487 (2.03e-10) | +0.340 (7.67e-11, 49) | +0.0973 (9.89e-11, 308) |
| MATSENSE vs UNIFORM | -0.047 (0.124) | -0.033 (0.225) | +0.020 (0.257, 7) | +0.0133 (0.00124, 308) |
| MATSENSE vs SHUFFLED | -0.013 (0.637) | -0.013 (0.637) | -0.013 (0.593, 14) | +0.0011 (0.851, 308) |
| MATSENSE vs SHUFFLED_LEVEL | -0.013 (0.637) | -0.013 (0.637) | -0.013 (0.593, 14) | +0.0011 (0.846, 308) |
| SHUFFLED vs UNIFORM | -0.033 (0.275) | -0.020 (0.513) | +0.033 (0.132, 11) | +0.0122 (0.0018, 308) |
