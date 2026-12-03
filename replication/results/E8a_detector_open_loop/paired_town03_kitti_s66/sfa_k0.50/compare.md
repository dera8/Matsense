# SFA3D, paired comparison between modes

| mode | car det/frame | on vehicle | off vehicle | actors in window | actors detected | recall | mean score |
|---|---:|---:|---:|---:|---:|---:|---:|
| MATSENSE | 0.05 | 0.05 | 0.00 | 1.55 | 0.05 | 0.034 | 0.582 |
| RAW | 0.01 | 0.01 | 0.00 | 1.55 | 0.01 | 0.009 | 0.213 |
| SHUFFLED | 0.08 | 0.08 | 0.00 | 1.55 | 0.08 | 0.052 | 0.438 |
| SHUFFLED_LEVEL | 0.08 | 0.08 | 0.00 | 1.55 | 0.08 | 0.052 | 0.437 |
| UNIFORM | 0.05 | 0.05 | 0.01 | 1.55 | 0.04 | 0.026 | 0.756 |

| a vs b | Δ det/frame (p) | Δ on vehicle (p) | Δ actors detected (p, frames differing) | Δ best score (p, pairs) |
|---|---|---|---|---|
| MATSENSE vs RAW | +0.040 (0.0578) | +0.040 (0.0578) | +0.040 (0.0578, 10) | +0.0182 (0.0166, 232) |
| UNIFORM vs RAW | +0.040 (0.0578) | +0.033 (0.0956) | +0.027 (0.157, 8) | +0.0177 (0.0357, 232) |
| MATSENSE vs UNIFORM | +0.000 (1) | +0.007 (0.564) | +0.013 (0.157, 2) | +0.0005 (1, 232) |
| MATSENSE vs SHUFFLED | -0.027 (0.157) | -0.027 (0.157) | -0.027 (0.157, 8) | -0.0026 (0.51, 232) |
| MATSENSE vs SHUFFLED_LEVEL | -0.027 (0.157) | -0.027 (0.157) | -0.027 (0.157, 8) | -0.0025 (0.51, 232) |
| SHUFFLED vs UNIFORM | +0.027 (0.157) | +0.033 (0.0588) | +0.040 (0.0143, 6) | +0.0031 (0.48, 232) |
