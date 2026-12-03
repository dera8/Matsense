# SFA3D, paired comparison between modes

| mode | car det/frame | on vehicle | off vehicle | actors in window | actors detected | recall | mean score |
|---|---:|---:|---:|---:|---:|---:|---:|
| MATSENSE | 1.37 | 1.37 | 0.01 | 4.17 | 1.36 | 0.326 | 0.665 |
| RAW | 0.67 | 0.67 | 0.01 | 4.17 | 0.67 | 0.160 | 0.583 |
| SHUFFLED | 1.18 | 1.17 | 0.01 | 4.17 | 1.16 | 0.278 | 0.628 |
| SHUFFLED_LEVEL | 1.18 | 1.17 | 0.01 | 4.17 | 1.16 | 0.278 | 0.628 |
| UNIFORM | 1.27 | 1.25 | 0.02 | 4.17 | 1.25 | 0.299 | 0.651 |

| a vs b | Δ det/frame (p) | Δ on vehicle (p) | Δ actors detected (p, frames differing) | Δ best score (p, pairs) |
|---|---|---|---|---|
| MATSENSE vs RAW | +0.700 (2.69e-13) | +0.700 (2.69e-13) | +0.693 (2.62e-13, 67) | +0.1234 (3.17e-34, 626) |
| UNIFORM vs RAW | +0.600 (1.53e-11) | +0.587 (2.22e-11) | +0.580 (2.15e-11, 56) | +0.1013 (6.37e-32, 626) |
| MATSENSE vs UNIFORM | +0.100 (0.00536) | +0.113 (0.00109) | +0.113 (0.00109, 21) | +0.0221 (1.53e-16, 626) |
| MATSENSE vs SHUFFLED | +0.193 (1.09e-05) | +0.200 (4.25e-06) | +0.200 (4.25e-06, 30) | +0.0422 (6.06e-24, 626) |
| MATSENSE vs SHUFFLED_LEVEL | +0.193 (1.09e-05) | +0.200 (4.25e-06) | +0.200 (4.25e-06, 30) | +0.0422 (5.99e-24, 626) |
| SHUFFLED vs UNIFORM | -0.093 (0.00284) | -0.087 (0.00456) | -0.087 (0.00456, 18) | -0.0201 (1.58e-15, 626) |
