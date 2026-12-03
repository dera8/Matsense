# SFA3D, paired comparison between modes

| mode | car det/frame | on vehicle | off vehicle | actors in window | actors detected | recall | mean score |
|---|---:|---:|---:|---:|---:|---:|---:|
| MATSENSE | 1.73 | 1.73 | 0.00 | 1.95 | 0.67 | 0.346 | 0.596 |
| RAW | 0.96 | 0.96 | 0.00 | 1.95 | 0.23 | 0.116 | 0.505 |
| SHUFFLED | 1.47 | 1.47 | 0.00 | 1.95 | 0.47 | 0.243 | 0.581 |
| SHUFFLED_LEVEL | 1.47 | 1.47 | 0.00 | 1.95 | 0.47 | 0.243 | 0.580 |
| UNIFORM | 1.53 | 1.52 | 0.01 | 1.95 | 0.49 | 0.253 | 0.627 |

| a vs b | Δ det/frame (p) | Δ on vehicle (p) | Δ actors detected (p, frames differing) | Δ best score (p, pairs) |
|---|---|---|---|---|
| MATSENSE vs RAW | +0.767 (1.82e-14) | +0.767 (1.82e-14) | +0.447 (1.39e-11, 53) | +0.1472 (4.98e-18, 292) |
| UNIFORM vs RAW | +0.567 (4.3e-13) | +0.560 (4.3e-13) | +0.267 (9.59e-09, 36) | +0.1001 (1.54e-13, 292) |
| MATSENSE vs UNIFORM | +0.200 (2.72e-06) | +0.207 (7.86e-07) | +0.180 (3.66e-06, 23) | +0.0471 (2.34e-14, 292) |
| MATSENSE vs SHUFFLED | +0.260 (2.03e-07) | +0.260 (2.03e-07) | +0.200 (2.43e-06, 25) | +0.0649 (1.22e-16, 292) |
| MATSENSE vs SHUFFLED_LEVEL | +0.260 (2.03e-07) | +0.260 (2.03e-07) | +0.200 (2.43e-06, 25) | +0.0649 (1.22e-16, 292) |
| SHUFFLED vs UNIFORM | -0.060 (0.0598) | -0.053 (0.0736) | -0.020 (0.405, 13) | -0.0178 (9.82e-05, 292) |
