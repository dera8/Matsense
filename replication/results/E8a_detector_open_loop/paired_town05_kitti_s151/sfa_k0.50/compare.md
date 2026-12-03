# SFA3D, paired comparison between modes

| mode | car det/frame | on vehicle | off vehicle | actors in window | actors detected | recall | mean score |
|---|---:|---:|---:|---:|---:|---:|---:|
| MATSENSE | 0.62 | 0.62 | 0.00 | 4.17 | 0.62 | 0.149 | 0.558 |
| RAW | 0.10 | 0.10 | 0.00 | 4.17 | 0.10 | 0.024 | 0.368 |
| SHUFFLED | 0.55 | 0.55 | 0.00 | 4.17 | 0.55 | 0.131 | 0.583 |
| SHUFFLED_LEVEL | 0.55 | 0.55 | 0.00 | 4.17 | 0.55 | 0.131 | 0.583 |
| UNIFORM | 0.58 | 0.57 | 0.01 | 4.17 | 0.57 | 0.137 | 0.570 |

| a vs b | Δ det/frame (p) | Δ on vehicle (p) | Δ actors detected (p, frames differing) | Δ best score (p, pairs) |
|---|---|---|---|---|
| MATSENSE vs RAW | +0.520 (1.82e-10) | +0.520 (1.82e-10) | +0.520 (1.82e-10, 53) | +0.0741 (1.01e-16, 626) |
| UNIFORM vs RAW | +0.480 (1.35e-09) | +0.473 (1.25e-09) | +0.473 (1.25e-09, 46) | +0.0695 (1.08e-15, 626) |
| MATSENSE vs UNIFORM | +0.040 (0.157) | +0.047 (0.0896) | +0.047 (0.0896, 14) | +0.0046 (0.0165, 626) |
| MATSENSE vs SHUFFLED | +0.073 (0.00763) | +0.073 (0.00763) | +0.073 (0.00763, 17) | +0.0065 (0.0486, 626) |
| MATSENSE vs SHUFFLED_LEVEL | +0.073 (0.00763) | +0.073 (0.00763) | +0.073 (0.00763, 17) | +0.0065 (0.0474, 626) |
| SHUFFLED vs UNIFORM | -0.033 (0.166) | -0.027 (0.248) | -0.027 (0.248, 12) | -0.0019 (0.963, 626) |
