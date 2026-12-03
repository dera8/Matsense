# SFA3D detector across sequences

Outcome: recorded vehicles detected per frame; entries are per-sequence mean differences (per-frame Wilcoxon p, frames differing). Frames are consecutive, so per-sequence p is optimistic.

## k = 0.30 (primary)

| sequence | frames | actors in window | detected MATSENSE / UNIFORM / SHUFFLED / RAW | MATSENSE - UNIFORM | MATSENSE - SHUFFLED | SHUFFLED - UNIFORM | UNIFORM - RAW |
|---|---:|---:|---|---|---|---|---|
| paired_kitti_001 (excluded) | 150 | 4.31 | 1.03 / 0.72 / 0.71 / 0.45 | +0.313 (3.8e-09, 48) | +0.327 (2.7e-09, 49) | -0.013 (0.67, 19) | +0.273 (4e-08, 40) |
| paired_town01_kitti_s128 | 150 | 1.56 | 0.53 / 0.39 / 0.39 / 0.29 | +0.133 (2e-05, 19) | +0.133 (3.4e-05, 18) | +0.000 (1, 4) | +0.100 (0.00027, 14) |
| paired_town01_kitti_s191 | 150 | 0.68 | 0.31 / 0.25 / 0.30 / 0.19 | +0.060 (0.0027, 9) | +0.013 (0.16, 2) | +0.047 (0.0082, 7) | +0.067 (0.0016, 10) |
| paired_town01_kitti_s64 | 150 | 2.51 | 0.97 / 0.79 / 0.75 / 0.56 | +0.187 (1.6e-06, 28) | +0.220 (1.4e-07, 30) | -0.033 (0.17, 13) | +0.227 (8.7e-08, 31) |
| paired_town03_kitti_s132 | 150 | 1.71 | 0.56 / 0.42 / 0.46 / 0.18 | +0.140 (2.9e-05, 19) | +0.100 (0.00063, 13) | +0.040 (0.014, 6) | +0.240 (3.3e-07, 30) |
| paired_town03_kitti_s198 | 150 | 2.61 | 1.11 / 0.75 / 0.59 / 0.25 | +0.360 (2.3e-09, 42) | +0.520 (1.8e-11, 55) | -0.160 (6.8e-05, 24) | +0.507 (3.3e-10, 49) |
| paired_town03_kitti_s66 | 150 | 1.55 | 0.25 / 0.18 / 0.17 / 0.05 | +0.073 (0.00091, 11) | +0.087 (0.00079, 15) | -0.013 (0.32, 4) | +0.133 (2e-05, 19) |
| paired_town05_kitti_s151 | 150 | 4.17 | 1.36 / 1.25 / 1.16 / 0.67 | +0.113 (0.0011, 21) | +0.200 (4.3e-06, 30) | -0.087 (0.0046, 18) | +0.580 (2.1e-11, 56) |
| paired_town05_kitti_s226 | 150 | 2.05 | 0.65 / 0.62 / 0.59 / 0.43 | +0.033 (0.17, 13) | +0.060 (0.013, 13) | -0.027 (0.21, 10) | +0.193 (4.5e-07, 30) |
| paired_town05_kitti_s76 | 150 | 2.81 | 0.92 / 0.76 / 0.69 / 0.39 | +0.160 (1.2e-05, 24) | +0.227 (5.9e-07, 31) | -0.067 (0.049, 20) | +0.367 (1.5e-09, 42) |
| paired_town10hd_kitti_s116 | 150 | 1.95 | 0.67 / 0.49 / 0.47 / 0.23 | +0.180 (3.7e-06, 23) | +0.200 (2.4e-06, 25) | -0.020 (0.41, 13) | +0.267 (9.6e-09, 36) |
| paired_town10hd_kitti_s39 | 150 | 3.34 | 1.05 / 0.97 / 0.87 / 0.54 | +0.087 (0.00079, 15) | +0.180 (1.3e-06, 25) | -0.093 (0.0043, 18) | +0.427 (1.9e-10, 48) |
| paired_town10hd_kitti_s78 | 150 | 2.04 | 0.65 / 0.57 / 0.46 / 0.20 | +0.087 (0.003, 13) | +0.193 (4.7e-07, 27) | -0.107 (0.00016, 18) | +0.367 (1.2e-11, 50) |

Across sequences (excluded ones left out):

- MATSENSE - UNIFORM: n = 12, mean +0.134, median +0.123, positive 12, negative 0, exact Wilcoxon p = 0.000488
- MATSENSE - SHUFFLED: n = 12, mean +0.178, median +0.187, positive 12, negative 0, exact Wilcoxon p = 0.000488
- SHUFFLED - UNIFORM: n = 12, mean -0.043, median -0.030, positive 2, negative 9, exact Wilcoxon p = 0.0505
- UNIFORM - RAW: n = 12, mean +0.289, median +0.253, positive 12, negative 0, exact Wilcoxon p = 0.000488

## k = 0.50 (sensitivity)

| sequence | frames | actors in window | detected MATSENSE / UNIFORM / SHUFFLED / RAW | MATSENSE - UNIFORM | MATSENSE - SHUFFLED | SHUFFLED - UNIFORM | UNIFORM - RAW |
|---|---:|---:|---|---|---|---|---|
| paired_kitti_001 (excluded) | 150 | 4.31 | 0.43 / 0.33 / 0.34 / 0.06 | +0.100 (0.011, 26) | +0.087 (0.028, 32) | +0.013 (0.68, 24) | +0.267 (1.1e-07, 41) |
| paired_town01_kitti_s128 | 150 | 1.56 | 0.27 / 0.22 / 0.28 / 0.03 | +0.047 (0.09, 17) | -0.013 (0.64, 18) | +0.060 (0.013, 13) | +0.193 (1.9e-07, 31) |
| paired_town01_kitti_s191 | 150 | 0.68 | 0.19 / 0.17 / 0.19 / 0.01 | +0.013 (0.32, 4) | -0.007 (0.32, 1) | +0.020 (0.083, 3) | +0.167 (1.5e-06, 27) |
| paired_town01_kitti_s64 | 150 | 2.51 | 0.54 / 0.49 / 0.60 / 0.10 | +0.053 (0.074, 17) | -0.060 (0.071, 19) | +0.113 (0.0016, 23) | +0.387 (9.4e-13, 63) |
| paired_town03_kitti_s132 | 150 | 1.71 | 0.18 / 0.17 / 0.18 / 0.03 | +0.007 (0.32, 1) | +0.000 (1, 2) | +0.007 (0.56, 3) | +0.147 (1.6e-05, 23) |
| paired_town03_kitti_s198 | 150 | 2.61 | 0.23 / 0.20 / 0.27 / 0.07 | +0.027 (0.21, 10) | -0.040 (0.18, 17) | +0.067 (0.0075, 14) | +0.133 (0.0038, 36) |
| paired_town03_kitti_s66 | 150 | 1.55 | 0.05 / 0.04 / 0.08 / 0.01 | +0.013 (0.16, 2) | -0.027 (0.16, 8) | +0.040 (0.014, 6) | +0.027 (0.16, 8) |
| paired_town05_kitti_s151 | 150 | 4.17 | 0.62 / 0.57 / 0.55 / 0.10 | +0.047 (0.09, 14) | +0.073 (0.0076, 17) | -0.027 (0.25, 12) | +0.473 (1.2e-09, 46) |
| paired_town05_kitti_s226 | 150 | 2.05 | 0.39 / 0.37 / 0.40 / 0.03 | +0.020 (0.26, 7) | -0.013 (0.59, 14) | +0.033 (0.13, 11) | +0.340 (7.7e-11, 49) |
| paired_town05_kitti_s76 | 150 | 2.81 | 0.39 / 0.33 / 0.34 / 0.04 | +0.067 (0.0016, 10) | +0.053 (0.033, 14) | +0.013 (0.53, 10) | +0.287 (8.3e-08, 42) |
| paired_town10hd_kitti_s116 | 150 | 1.95 | 0.21 / 0.17 / 0.17 / 0.01 | +0.040 (0.014, 6) | +0.040 (0.014, 6) | +0.000 (1, 6) | +0.167 (5.7e-06, 25) |
| paired_town10hd_kitti_s39 | 150 | 3.34 | 0.49 / 0.43 / 0.49 / 0.01 | +0.067 (0.0075, 14) | +0.007 (0.82, 19) | +0.060 (0.013, 13) | +0.413 (1.5e-10, 54) |
| paired_town10hd_kitti_s78 | 150 | 2.04 | 0.21 / 0.17 / 0.15 / 0.01 | +0.040 (0.034, 8) | +0.067 (0.0075, 14) | -0.027 (0.16, 8) | +0.167 (3.4e-06, 26) |

Across sequences (excluded ones left out):

- MATSENSE - UNIFORM: n = 12, mean +0.037, median +0.040, positive 12, negative 0, exact Wilcoxon p = 0.000488
- MATSENSE - SHUFFLED: n = 12, mean +0.007, median -0.003, positive 5, negative 6, exact Wilcoxon p = 0.722
- SHUFFLED - UNIFORM: n = 12, mean +0.030, median +0.027, positive 9, negative 2, exact Wilcoxon p = 0.0327
- UNIFORM - RAW: n = 12, mean +0.242, median +0.180, positive 12, negative 0, exact Wilcoxon p = 0.000488
