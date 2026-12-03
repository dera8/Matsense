# SFA3D, paired comparison between modes

| mode | car det/frame | on vehicle | off vehicle | actors in window | actors detected | recall | mean score |
|---|---:|---:|---:|---:|---:|---:|---:|
| MATSENSE | 0.43 | 0.43 | 0.00 | 4.31 | 0.43 | 0.099 | 0.552 |
| RAW | 0.07 | 0.06 | 0.01 | 4.31 | 0.06 | 0.014 | 0.356 |
| SHUFFLED | 0.35 | 0.34 | 0.01 | 4.31 | 0.34 | 0.079 | 0.464 |
| SHUFFLED_LEVEL | 0.35 | 0.34 | 0.01 | 4.31 | 0.34 | 0.079 | 0.464 |
| UNIFORM | 0.33 | 0.33 | 0.01 | 4.31 | 0.33 | 0.076 | 0.516 |

| a vs b | Δ det/frame (p) | Δ on vehicle (p) | Δ actors detected (p, frames differing) | Δ best score (p, pairs) |
|---|---|---|---|---|
| MATSENSE vs RAW | +0.360 (2.28e-10) | +0.367 (7.95e-11) | +0.367 (7.95e-11, 56) | +0.0497 (6.65e-12, 646) |
| UNIFORM vs RAW | +0.267 (1.74e-07) | +0.267 (1.08e-07) | +0.267 (1.08e-07, 41) | +0.0342 (4.03e-09, 646) |
| MATSENSE vs UNIFORM | +0.093 (0.0192) | +0.100 (0.0111) | +0.100 (0.0111, 26) | +0.0155 (0.00019, 646) |
| MATSENSE vs SHUFFLED | +0.080 (0.0455) | +0.087 (0.028) | +0.087 (0.028, 32) | +0.0181 (0.00013, 646) |
| MATSENSE vs SHUFFLED_LEVEL | +0.080 (0.0455) | +0.087 (0.028) | +0.087 (0.028, 32) | +0.0181 (0.00013, 646) |
| SHUFFLED vs UNIFORM | +0.013 (0.683) | +0.013 (0.683) | +0.013 (0.683, 24) | -0.0025 (0.656, 646) |
