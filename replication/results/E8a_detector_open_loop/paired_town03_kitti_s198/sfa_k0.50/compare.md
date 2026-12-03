# SFA3D, paired comparison between modes

| mode | car det/frame | on vehicle | off vehicle | actors in window | actors detected | recall | mean score |
|---|---:|---:|---:|---:|---:|---:|---:|
| MATSENSE | 0.52 | 0.23 | 0.29 | 2.61 | 0.23 | 0.087 | 0.651 |
| RAW | 0.08 | 0.07 | 0.01 | 2.61 | 0.07 | 0.026 | 0.342 |
| SHUFFLED | 0.64 | 0.27 | 0.37 | 2.61 | 0.27 | 0.102 | 0.573 |
| SHUFFLED_LEVEL | 0.64 | 0.27 | 0.37 | 2.61 | 0.27 | 0.102 | 0.573 |
| UNIFORM | 0.77 | 0.20 | 0.57 | 2.61 | 0.20 | 0.077 | 0.641 |

| a vs b | Δ det/frame (p) | Δ on vehicle (p) | Δ actors detected (p, frames differing) | Δ best score (p, pairs) |
|---|---|---|---|---|
| MATSENSE vs RAW | +0.440 (9.49e-10) | +0.160 (0.000532) | +0.160 (0.000532, 39) | +0.0477 (1.74e-06, 392) |
| UNIFORM vs RAW | +0.687 (8.22e-13) | +0.133 (0.00379) | +0.133 (0.00379, 36) | +0.0403 (1.7e-05, 392) |
| MATSENSE vs UNIFORM | -0.247 (9.09e-06) | +0.027 (0.206) | +0.027 (0.206, 10) | +0.0074 (0.0367, 392) |
| MATSENSE vs SHUFFLED | -0.120 (0.0156) | -0.040 (0.18) | -0.040 (0.18, 17) | -0.0020 (0.941, 392) |
| MATSENSE vs SHUFFLED_LEVEL | -0.120 (0.0156) | -0.040 (0.18) | -0.040 (0.18, 17) | -0.0020 (0.941, 392) |
| SHUFFLED vs UNIFORM | -0.127 (0.0107) | +0.067 (0.00753) | +0.067 (0.00753, 14) | +0.0094 (0.033, 392) |
