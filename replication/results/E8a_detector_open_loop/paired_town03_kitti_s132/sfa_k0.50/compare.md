# SFA3D, paired comparison between modes

| mode | car det/frame | on vehicle | off vehicle | actors in window | actors detected | recall | mean score |
|---|---:|---:|---:|---:|---:|---:|---:|
| MATSENSE | 0.20 | 0.18 | 0.02 | 1.71 | 0.18 | 0.105 | 0.683 |
| RAW | 0.05 | 0.03 | 0.02 | 1.71 | 0.03 | 0.016 | 0.402 |
| SHUFFLED | 0.20 | 0.18 | 0.02 | 1.71 | 0.18 | 0.105 | 0.649 |
| SHUFFLED_LEVEL | 0.20 | 0.18 | 0.02 | 1.71 | 0.18 | 0.105 | 0.649 |
| UNIFORM | 0.19 | 0.17 | 0.02 | 1.71 | 0.17 | 0.101 | 0.658 |

| a vs b | Δ det/frame (p) | Δ on vehicle (p) | Δ actors detected (p, frames differing) | Δ best score (p, pairs) |
|---|---|---|---|---|
| MATSENSE vs RAW | +0.147 (3.37e-05) | +0.147 (3.37e-05) | +0.153 (2.04e-05, 23) | +0.0655 (8.07e-06, 257) |
| UNIFORM vs RAW | +0.140 (9.95e-05) | +0.140 (2.67e-05) | +0.147 (1.6e-05, 23) | +0.0603 (1.23e-05, 257) |
| MATSENSE vs UNIFORM | +0.007 (0.564) | +0.007 (0.317) | +0.007 (0.317, 1) | +0.0053 (0.0225, 257) |
| MATSENSE vs SHUFFLED | +0.000 (1) | +0.000 (1) | +0.000 (1, 2) | +0.0036 (0.187, 257) |
| MATSENSE vs SHUFFLED_LEVEL | +0.000 (1) | +0.000 (1) | +0.000 (1, 2) | +0.0036 (0.187, 257) |
| SHUFFLED vs UNIFORM | +0.007 (0.564) | +0.007 (0.564) | +0.007 (0.564, 3) | +0.0017 (0.855, 257) |
