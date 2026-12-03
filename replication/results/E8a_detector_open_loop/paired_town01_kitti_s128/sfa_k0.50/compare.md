# SFA3D, paired comparison between modes

| mode | car det/frame | on vehicle | off vehicle | actors in window | actors detected | recall | mean score |
|---|---:|---:|---:|---:|---:|---:|---:|
| MATSENSE | 0.27 | 0.27 | 0.00 | 1.56 | 0.27 | 0.171 | 0.598 |
| RAW | 0.03 | 0.03 | 0.00 | 1.56 | 0.03 | 0.017 | 0.240 |
| SHUFFLED | 0.29 | 0.28 | 0.01 | 1.56 | 0.28 | 0.179 | 0.573 |
| SHUFFLED_LEVEL | 0.29 | 0.28 | 0.01 | 1.56 | 0.28 | 0.179 | 0.573 |
| UNIFORM | 0.22 | 0.22 | 0.00 | 1.56 | 0.22 | 0.141 | 0.631 |

| a vs b | Δ det/frame (p) | Δ on vehicle (p) | Δ actors detected (p, frames differing) | Δ best score (p, pairs) |
|---|---|---|---|---|
| MATSENSE vs RAW | +0.240 (5.22e-09) | +0.240 (5.22e-09) | +0.240 (5.22e-09, 38) | +0.0981 (3.03e-08, 234) |
| UNIFORM vs RAW | +0.193 (1.9e-07) | +0.193 (1.9e-07) | +0.193 (1.9e-07, 31) | +0.0849 (4.78e-07, 234) |
| MATSENSE vs UNIFORM | +0.047 (0.0896) | +0.047 (0.0896) | +0.047 (0.0896, 17) | +0.0131 (0.141, 234) |
| MATSENSE vs SHUFFLED | -0.020 (0.491) | -0.013 (0.637) | -0.013 (0.637, 18) | -0.0007 (0.888, 234) |
| MATSENSE vs SHUFFLED_LEVEL | -0.020 (0.491) | -0.013 (0.637) | -0.013 (0.637, 18) | -0.0007 (0.888, 234) |
| SHUFFLED vs UNIFORM | +0.067 (0.00753) | +0.060 (0.0126) | +0.060 (0.0126, 13) | +0.0139 (0.118, 234) |
