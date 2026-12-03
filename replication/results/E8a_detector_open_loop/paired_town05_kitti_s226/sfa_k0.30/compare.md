# SFA3D, paired comparison between modes

| mode | car det/frame | on vehicle | off vehicle | actors in window | actors detected | recall | mean score |
|---|---:|---:|---:|---:|---:|---:|---:|
| MATSENSE | 0.91 | 0.87 | 0.04 | 2.05 | 0.65 | 0.318 | 0.706 |
| RAW | 0.63 | 0.60 | 0.03 | 2.05 | 0.43 | 0.208 | 0.604 |
| SHUFFLED | 0.83 | 0.80 | 0.03 | 2.05 | 0.59 | 0.289 | 0.680 |
| SHUFFLED_LEVEL | 0.83 | 0.80 | 0.03 | 2.05 | 0.59 | 0.289 | 0.680 |
| UNIFORM | 0.90 | 0.85 | 0.05 | 2.05 | 0.62 | 0.302 | 0.655 |

| a vs b | Δ det/frame (p) | Δ on vehicle (p) | Δ actors detected (p, frames differing) | Δ best score (p, pairs) |
|---|---|---|---|---|
| MATSENSE vs RAW | +0.273 (5.47e-08) | +0.267 (4.48e-08) | +0.227 (7.62e-08, 37) | +0.0992 (2.61e-15, 308) |
| UNIFORM vs RAW | +0.267 (8.15e-08) | +0.247 (1.72e-07) | +0.193 (4.46e-07, 30) | +0.0724 (3.84e-14, 308) |
| MATSENSE vs UNIFORM | +0.007 (0.827) | +0.020 (0.439) | +0.033 (0.166, 13) | +0.0268 (2.27e-08, 308) |
| MATSENSE vs SHUFFLED | +0.073 (0.00451) | +0.067 (0.00753) | +0.060 (0.0126, 13) | +0.0282 (3.79e-09, 308) |
| MATSENSE vs SHUFFLED_LEVEL | +0.073 (0.00451) | +0.067 (0.00753) | +0.060 (0.0126, 13) | +0.0282 (3.71e-09, 308) |
| SHUFFLED vs UNIFORM | -0.067 (0.0184) | -0.047 (0.0522) | -0.027 (0.206, 10) | -0.0014 (0.737, 308) |
