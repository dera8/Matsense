# SFA3D, paired comparison between modes

| mode | car det/frame | on vehicle | off vehicle | actors in window | actors detected | recall | mean score |
|---|---:|---:|---:|---:|---:|---:|---:|
| MATSENSE | 0.19 | 0.19 | 0.01 | 0.68 | 0.19 | 0.275 | 0.736 |
| RAW | 0.01 | 0.01 | 0.01 | 0.68 | 0.01 | 0.010 | 0.770 |
| SHUFFLED | 0.21 | 0.19 | 0.01 | 0.68 | 0.19 | 0.284 | 0.713 |
| SHUFFLED_LEVEL | 0.21 | 0.19 | 0.01 | 0.68 | 0.19 | 0.284 | 0.713 |
| UNIFORM | 0.19 | 0.17 | 0.01 | 0.68 | 0.17 | 0.255 | 0.678 |

| a vs b | Δ det/frame (p) | Δ on vehicle (p) | Δ actors detected (p, frames differing) | Δ best score (p, pairs) |
|---|---|---|---|---|
| MATSENSE vs RAW | +0.180 (1.24e-06) | +0.180 (5.34e-07) | +0.180 (5.34e-07, 29) | +0.1946 (1.32e-05, 102) |
| UNIFORM vs RAW | +0.173 (2.07e-06) | +0.167 (1.5e-06) | +0.167 (1.5e-06, 27) | +0.1653 (3.23e-05, 102) |
| MATSENSE vs UNIFORM | +0.007 (0.655) | +0.013 (0.317) | +0.013 (0.317, 4) | +0.0292 (0.00206, 102) |
| MATSENSE vs SHUFFLED | -0.013 (0.157) | -0.007 (0.317) | -0.007 (0.317, 1) | -0.0007 (0.581, 102) |
| MATSENSE vs SHUFFLED_LEVEL | -0.013 (0.157) | -0.007 (0.317) | -0.007 (0.317, 1) | -0.0006 (0.611, 102) |
| SHUFFLED vs UNIFORM | +0.020 (0.0833) | +0.020 (0.0833) | +0.020 (0.0833, 3) | +0.0299 (0.000563, 102) |
