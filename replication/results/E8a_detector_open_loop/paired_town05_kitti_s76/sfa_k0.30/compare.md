# SFA3D, paired comparison between modes

| mode | car det/frame | on vehicle | off vehicle | actors in window | actors detected | recall | mean score |
|---|---:|---:|---:|---:|---:|---:|---:|
| MATSENSE | 0.95 | 0.95 | 0.00 | 2.81 | 0.92 | 0.328 | 0.655 |
| RAW | 0.41 | 0.41 | 0.00 | 2.81 | 0.39 | 0.140 | 0.622 |
| SHUFFLED | 0.73 | 0.72 | 0.01 | 2.81 | 0.69 | 0.247 | 0.645 |
| SHUFFLED_LEVEL | 0.73 | 0.72 | 0.01 | 2.81 | 0.69 | 0.247 | 0.645 |
| UNIFORM | 0.80 | 0.79 | 0.01 | 2.81 | 0.76 | 0.271 | 0.658 |

| a vs b | Δ det/frame (p) | Δ on vehicle (p) | Δ actors detected (p, frames differing) | Δ best score (p, pairs) |
|---|---|---|---|---|
| MATSENSE vs RAW | +0.540 (4.59e-13) | +0.540 (4.59e-13) | +0.527 (7.42e-13, 60) | +0.1277 (3.97e-24, 421) |
| UNIFORM vs RAW | +0.387 (5.57e-10) | +0.380 (9.09e-10) | +0.367 (1.48e-09, 42) | +0.0910 (6.44e-20, 421) |
| MATSENSE vs UNIFORM | +0.153 (3.73e-05) | +0.160 (1.23e-05) | +0.160 (1.23e-05, 24) | +0.0367 (2.82e-16, 421) |
| MATSENSE vs SHUFFLED | +0.220 (4.58e-06) | +0.233 (7.13e-07) | +0.227 (5.86e-07, 31) | +0.0555 (5.59e-19, 421) |
| MATSENSE vs SHUFFLED_LEVEL | +0.220 (4.58e-06) | +0.233 (7.13e-07) | +0.227 (5.86e-07, 31) | +0.0556 (5.49e-19, 421) |
| SHUFFLED vs UNIFORM | -0.067 (0.0652) | -0.073 (0.0397) | -0.067 (0.0493, 20) | -0.0188 (3.18e-08, 421) |
