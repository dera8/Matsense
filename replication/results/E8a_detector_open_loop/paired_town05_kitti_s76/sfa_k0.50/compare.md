# SFA3D, paired comparison between modes

| mode | car det/frame | on vehicle | off vehicle | actors in window | actors detected | recall | mean score |
|---|---:|---:|---:|---:|---:|---:|---:|
| MATSENSE | 0.39 | 0.39 | 0.00 | 2.81 | 0.39 | 0.140 | 0.617 |
| RAW | 0.05 | 0.04 | 0.01 | 2.81 | 0.04 | 0.014 | 0.387 |
| SHUFFLED | 0.34 | 0.34 | 0.00 | 2.81 | 0.34 | 0.121 | 0.640 |
| SHUFFLED_LEVEL | 0.34 | 0.34 | 0.00 | 2.81 | 0.34 | 0.121 | 0.640 |
| UNIFORM | 0.34 | 0.34 | 0.00 | 2.81 | 0.33 | 0.116 | 0.638 |

| a vs b | Δ det/frame (p) | Δ on vehicle (p) | Δ actors detected (p, frames differing) | Δ best score (p, pairs) |
|---|---|---|---|---|
| MATSENSE vs RAW | +0.347 (1.41e-09) | +0.353 (8.77e-10) | +0.353 (8.77e-10, 49) | +0.0809 (1.13e-10, 421) |
| UNIFORM vs RAW | +0.293 (5.19e-08) | +0.300 (3.26e-08) | +0.287 (8.25e-08, 42) | +0.0688 (9.51e-09, 421) |
| MATSENSE vs UNIFORM | +0.053 (0.0209) | +0.053 (0.0209) | +0.067 (0.00157, 10) | +0.0122 (1.28e-05, 421) |
| MATSENSE vs SHUFFLED | +0.053 (0.0325) | +0.053 (0.0325) | +0.053 (0.0325, 14) | +0.0089 (0.0396, 421) |
| MATSENSE vs SHUFFLED_LEVEL | +0.053 (0.0325) | +0.053 (0.0325) | +0.053 (0.0325, 14) | +0.0089 (0.0396, 421) |
| SHUFFLED vs UNIFORM | +0.000 (1) | +0.000 (1) | +0.013 (0.527, 10) | +0.0032 (0.191, 421) |
