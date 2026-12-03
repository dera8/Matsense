# SFA3D, paired comparison between modes

| mode | car det/frame | on vehicle | off vehicle | actors in window | actors detected | recall | mean score |
|---|---:|---:|---:|---:|---:|---:|---:|
| MATSENSE | 2.23 | 1.11 | 1.12 | 2.61 | 1.11 | 0.426 | 0.623 |
| RAW | 1.06 | 0.25 | 0.81 | 2.61 | 0.25 | 0.094 | 0.616 |
| SHUFFLED | 1.65 | 0.59 | 1.05 | 2.61 | 0.59 | 0.227 | 0.537 |
| SHUFFLED_LEVEL | 1.65 | 0.59 | 1.05 | 2.61 | 0.59 | 0.227 | 0.537 |
| UNIFORM | 1.91 | 0.75 | 1.15 | 2.61 | 0.75 | 0.288 | 0.548 |

| a vs b | Δ det/frame (p) | Δ on vehicle (p) | Δ actors detected (p, frames differing) | Δ best score (p, pairs) |
|---|---|---|---|---|
| MATSENSE vs RAW | +1.173 (6.03e-19) | +0.867 (2.38e-13) | +0.867 (2.38e-13, 69) | +0.2071 (9.64e-29, 392) |
| UNIFORM vs RAW | +0.847 (1.63e-16) | +0.507 (3.34e-10) | +0.507 (3.34e-10, 49) | +0.0998 (1.88e-19, 392) |
| MATSENSE vs UNIFORM | +0.327 (2.26e-07) | +0.360 (2.25e-09) | +0.360 (2.25e-09, 42) | +0.1073 (1.05e-26, 392) |
| MATSENSE vs SHUFFLED | +0.587 (7.41e-13) | +0.520 (1.83e-11) | +0.520 (1.83e-11, 55) | +0.1432 (9.64e-29, 392) |
| MATSENSE vs SHUFFLED_LEVEL | +0.587 (7.41e-13) | +0.520 (1.83e-11) | +0.520 (1.83e-11, 55) | +0.1432 (9.64e-29, 392) |
| SHUFFLED vs UNIFORM | -0.260 (3.15e-07) | -0.160 (6.78e-05) | -0.160 (6.78e-05, 24) | -0.0359 (4.16e-13, 392) |
