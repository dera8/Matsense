# SFA3D, paired comparison between modes

| mode | car det/frame | on vehicle | off vehicle | actors in window | actors detected | recall | mean score |
|---|---:|---:|---:|---:|---:|---:|---:|
| MATSENSE | 0.63 | 0.60 | 0.03 | 1.56 | 0.53 | 0.338 | 0.682 |
| RAW | 0.35 | 0.34 | 0.01 | 1.56 | 0.29 | 0.188 | 0.619 |
| SHUFFLED | 0.49 | 0.47 | 0.03 | 1.56 | 0.39 | 0.252 | 0.675 |
| SHUFFLED_LEVEL | 0.49 | 0.47 | 0.03 | 1.56 | 0.39 | 0.252 | 0.675 |
| UNIFORM | 0.51 | 0.47 | 0.05 | 1.56 | 0.39 | 0.252 | 0.670 |

| a vs b | Δ det/frame (p) | Δ on vehicle (p) | Δ actors detected (p, frames differing) | Δ best score (p, pairs) |
|---|---|---|---|---|
| MATSENSE vs RAW | +0.287 (1.31e-08) | +0.260 (9.62e-08) | +0.233 (1.97e-07, 30) | +0.1140 (4.67e-12, 234) |
| UNIFORM vs RAW | +0.167 (2.52e-06) | +0.127 (5.7e-05) | +0.100 (0.000275, 14) | +0.0527 (7.66e-07, 234) |
| MATSENSE vs UNIFORM | +0.120 (0.000415) | +0.133 (4.46e-05) | +0.133 (2.01e-05, 19) | +0.0614 (2.72e-11, 234) |
| MATSENSE vs SHUFFLED | +0.140 (4.46e-05) | +0.133 (7.44e-05) | +0.133 (3.38e-05, 18) | +0.0600 (1.21e-09, 234) |
| MATSENSE vs SHUFFLED_LEVEL | +0.140 (4.46e-05) | +0.133 (7.44e-05) | +0.133 (3.38e-05, 18) | +0.0600 (1.21e-09, 234) |
| SHUFFLED vs UNIFORM | -0.020 (0.317) | +0.000 (1) | +0.000 (1, 4) | +0.0013 (0.403, 234) |
