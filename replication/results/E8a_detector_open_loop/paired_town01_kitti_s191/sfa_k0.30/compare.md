# SFA3D, paired comparison between modes

| mode | car det/frame | on vehicle | off vehicle | actors in window | actors detected | recall | mean score |
|---|---:|---:|---:|---:|---:|---:|---:|
| MATSENSE | 0.33 | 0.31 | 0.02 | 0.68 | 0.31 | 0.461 | 0.745 |
| RAW | 0.19 | 0.19 | 0.01 | 0.68 | 0.19 | 0.275 | 0.762 |
| SHUFFLED | 0.38 | 0.30 | 0.08 | 0.68 | 0.30 | 0.441 | 0.739 |
| SHUFFLED_LEVEL | 0.38 | 0.30 | 0.08 | 0.68 | 0.30 | 0.441 | 0.739 |
| UNIFORM | 0.33 | 0.25 | 0.08 | 0.68 | 0.25 | 0.373 | 0.767 |

| a vs b | Δ det/frame (p) | Δ on vehicle (p) | Δ actors detected (p, frames differing) | Δ best score (p, pairs) |
|---|---|---|---|---|
| MATSENSE vs RAW | +0.140 (1.19e-05) | +0.127 (3.38e-05) | +0.127 (3.38e-05, 18) | +0.1341 (1.5e-08, 102) |
| UNIFORM vs RAW | +0.140 (2.01e-05) | +0.067 (0.00157) | +0.067 (0.00157, 10) | +0.0764 (2.34e-07, 102) |
| MATSENSE vs UNIFORM | +0.000 (1) | +0.060 (0.0027) | +0.060 (0.0027, 9) | +0.0577 (1.18e-05, 102) |
| MATSENSE vs SHUFFLED | -0.047 (0.0522) | +0.013 (0.157) | +0.013 (0.157, 2) | +0.0172 (0.00275, 102) |
| MATSENSE vs SHUFFLED_LEVEL | -0.047 (0.0522) | +0.013 (0.157) | +0.013 (0.157, 2) | +0.0172 (0.00275, 102) |
| SHUFFLED vs UNIFORM | +0.047 (0.0196) | +0.047 (0.00815) | +0.047 (0.00815, 7) | +0.0405 (2.75e-05, 102) |
