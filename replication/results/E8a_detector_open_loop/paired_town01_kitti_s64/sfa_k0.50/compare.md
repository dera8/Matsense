# SFA3D, paired comparison between modes

| mode | car det/frame | on vehicle | off vehicle | actors in window | actors detected | recall | mean score |
|---|---:|---:|---:|---:|---:|---:|---:|
| MATSENSE | 0.54 | 0.54 | 0.00 | 2.51 | 0.54 | 0.215 | 0.638 |
| RAW | 0.13 | 0.10 | 0.03 | 2.51 | 0.10 | 0.040 | 0.420 |
| SHUFFLED | 0.63 | 0.60 | 0.03 | 2.51 | 0.60 | 0.239 | 0.641 |
| SHUFFLED_LEVEL | 0.63 | 0.60 | 0.03 | 2.51 | 0.60 | 0.239 | 0.641 |
| UNIFORM | 0.49 | 0.49 | 0.01 | 2.51 | 0.49 | 0.194 | 0.628 |

| a vs b | Δ det/frame (p) | Δ on vehicle (p) | Δ actors detected (p, frames differing) | Δ best score (p, pairs) |
|---|---|---|---|---|
| MATSENSE vs RAW | +0.407 (3.89e-11) | +0.440 (6.47e-13) | +0.440 (6.47e-13, 72) | +0.1206 (6.6e-14, 376) |
| UNIFORM vs RAW | +0.360 (5.81e-11) | +0.387 (9.38e-13) | +0.387 (9.38e-13, 63) | +0.1052 (2.59e-13, 376) |
| MATSENSE vs UNIFORM | +0.047 (0.127) | +0.053 (0.0736) | +0.053 (0.0736, 17) | +0.0155 (0.00901, 376) |
| MATSENSE vs SHUFFLED | -0.093 (0.0106) | -0.060 (0.0709) | -0.060 (0.0709, 19) | -0.0160 (0.0739, 376) |
| MATSENSE vs SHUFFLED_LEVEL | -0.093 (0.0106) | -0.060 (0.0709) | -0.060 (0.0709, 19) | -0.0160 (0.0739, 376) |
| SHUFFLED vs UNIFORM | +0.140 (0.00026) | +0.113 (0.00161) | +0.113 (0.00161, 23) | +0.0314 (7.36e-07, 376) |
