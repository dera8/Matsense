# SFA3D, paired comparison between modes

| mode | car det/frame | on vehicle | off vehicle | actors in window | actors detected | recall | mean score |
|---|---:|---:|---:|---:|---:|---:|---:|
| MATSENSE | 1.01 | 0.97 | 0.04 | 2.51 | 0.97 | 0.388 | 0.693 |
| RAW | 0.58 | 0.56 | 0.02 | 2.51 | 0.56 | 0.223 | 0.683 |
| SHUFFLED | 0.79 | 0.75 | 0.03 | 2.51 | 0.75 | 0.301 | 0.708 |
| SHUFFLED_LEVEL | 0.79 | 0.75 | 0.03 | 2.51 | 0.75 | 0.301 | 0.708 |
| UNIFORM | 0.87 | 0.79 | 0.09 | 2.51 | 0.79 | 0.314 | 0.702 |

| a vs b | Δ det/frame (p) | Δ on vehicle (p) | Δ actors detected (p, frames differing) | Δ best score (p, pairs) |
|---|---|---|---|---|
| MATSENSE vs RAW | +0.433 (2.71e-11) | +0.413 (2.88e-11) | +0.413 (2.88e-11, 51) | +0.1164 (1.58e-24, 376) |
| UNIFORM vs RAW | +0.293 (2.66e-08) | +0.227 (8.67e-08) | +0.227 (8.67e-08, 31) | +0.0677 (5.96e-19, 376) |
| MATSENSE vs UNIFORM | +0.140 (0.000774) | +0.187 (1.64e-06) | +0.187 (1.64e-06, 28) | +0.0487 (8.58e-17, 376) |
| MATSENSE vs SHUFFLED | +0.227 (8.67e-08) | +0.220 (1.44e-07) | +0.220 (1.44e-07, 30) | +0.0562 (7.65e-16, 376) |
| MATSENSE vs SHUFFLED_LEVEL | +0.227 (8.67e-08) | +0.220 (1.44e-07) | +0.220 (1.44e-07, 30) | +0.0562 (7.65e-16, 376) |
| SHUFFLED vs UNIFORM | -0.087 (0.00671) | -0.033 (0.166) | -0.033 (0.166, 13) | -0.0075 (0.258, 376) |
