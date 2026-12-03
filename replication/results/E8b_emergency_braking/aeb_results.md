# AEB study, perception SFA3D

Maps: aeb_town03_r2, aeb_town10hd_r2, aeb_town05_r2, aeb_town01_r2. Sites: 19. Instances evaluated: 494 (456 with a target, 38 empty-lane). Not run: 0.

Oracle (gate 3): 0 collisions over 456 instances.

Run-to-run noise aeb_town03_r2: 856/880 frames differ, 0 trigger and 0 collision outcomes changed out of 90
Run-to-run noise aeb_town10hd_r2: 2/707 frames differ, 0 trigger and 0 collision outcomes changed out of 90
Run-to-run noise aeb_town05_r2: 93/880 frames differ, 0 trigger and 0 collision outcomes changed out of 90
Run-to-run noise aeb_town01_r2: 5/880 frames differ, 0 trigger and 0 collision outcomes changed out of 90

## k = 0.30 (primary)

| mode | collisions | of | mean impact speed (m/s) among collisions | phantom brakes (S0) |
|---|---:|---:|---:|---:|
| RAW | 171 | 456 | 6.31 | 0 / 38 |
| UNIFORM | 83 | 456 | 4.76 | 0 / 38 |
| MATSENSE | 38 | 456 | 4.08 | 0 / 38 |
| SHUFFLED | 96 | 456 | 4.58 | 0 / 38 |

| contrast (a - b) | sites + / - / 0 | mean per-site diff | exact Wilcoxon p | a collides, b not | b collides, a not |
|---|---|---:|---:|---:|---:|
| MATSENSE - UNIFORM | 0 / 11 / 8 | -2.37 | 0.000977 | 0 | 45 |
| MATSENSE - SHUFFLED | 0 / 15 / 4 | -3.05 | 6.1e-05 | 0 | 58 |
| UNIFORM - RAW | 0 / 15 / 4 | -4.63 | 6.1e-05 | 0 | 88 |
| SHUFFLED - UNIFORM | 7 / 2 / 10 | +0.68 | 0.301 | 24 | 11 |

## k = 0.50 (sensitivity)

| mode | collisions | of | mean impact speed (m/s) among collisions | phantom brakes (S0) |
|---|---:|---:|---:|---:|
| RAW | 331 | 456 | 8.37 | 0 / 38 |
| UNIFORM | 170 | 456 | 6.28 | 0 / 38 |
| MATSENSE | 166 | 456 | 6.73 | 0 / 38 |
| SHUFFLED | 112 | 456 | 5.47 | 0 / 38 |

| contrast (a - b) | sites + / - / 0 | mean per-site diff | exact Wilcoxon p | a collides, b not | b collides, a not |
|---|---|---:|---:|---:|---:|
| MATSENSE - UNIFORM | 4 / 6 / 9 | -0.21 | 0.557 | 8 | 12 |
| MATSENSE - SHUFFLED | 16 / 1 / 2 | +2.84 | 4.58e-05 | 57 | 3 |
| UNIFORM - RAW | 0 / 19 / 0 | -8.47 | 3.81e-06 | 45 | 206 |
| SHUFFLED - UNIFORM | 0 / 16 / 3 | -3.05 | 3.05e-05 | 2 | 60 |

## Primary tests, Holm-adjusted (over the tests run so far)

- MATSENSE - UNIFORM, k 0.30: p = 0.000977, Holm p = 0.000977
- MATSENSE - SHUFFLED, k 0.30: p = 6.1e-05, Holm p = 0.000122

## Discordant instances at k 0.30 (primary contrasts)

- MATSENSE collides, UNIFORM does not: none
- UNIFORM collides, MATSENSE does not: town03_p106_S2_v50_model3, town03_p54_S1_v50_model3, town03_p54_S2_v50_prius, town03_p54_S3_v50_patrol, town10hd_p64_S1_v50_model3, town10hd_p64_S1_v50_patrol, town10hd_p64_S1_v50_prius, town10hd_p64_S2_v50_model3, town10hd_p64_S2_v50_prius, town10hd_p99_S1_v50_cooper_s, town10hd_p99_S3_v50_patrol, town10hd_p99_S3_v50_prius, town05_p120_S1_v50_cooper_s, town05_p120_S2_v50_cooper_s, town05_p120_S2_v50_model3, town05_p120_S2_v50_patrol, town05_p120_S3_v50_model3, town05_p63_S2_v50_cooper_s, town05_p63_S2_v50_model3, town05_p63_S2_v50_patrol, town01_p102_S1_v50_model3, town01_p102_S1_v50_patrol, town01_p102_S1_v50_prius, town01_p102_S2_v50_model3, town01_p102_S2_v50_prius, town01_p102_S3_v50_cooper_s, town01_p102_S3_v50_patrol, town01_p102_S3_v50_prius, town01_p14_S1_v50_cooper_s, town01_p14_S2_v50_patrol, town01_p14_S3_v50_model3, town01_p14_S3_v50_prius, town01_p154_S1_v50_model3, town01_p205_S1_v50_cooper_s, town01_p205_S2_v50_model3, town01_p205_S2_v50_prius, town01_p53_S1_v50_model3, town01_p53_S1_v50_patrol, town01_p53_S1_v50_prius, town01_p53_S2_v50_model3, town01_p53_S2_v50_prius, town01_p53_S3_v50_cooper_s, town01_p53_S3_v50_model3, town01_p53_S3_v50_patrol, town01_p53_S3_v50_prius
- MATSENSE collides, SHUFFLED does not: none
- SHUFFLED collides, MATSENSE does not: town03_p0_S1_v50_cooper_s, town03_p0_S1_v50_patrol, town03_p0_S3_v50_patrol, town03_p106_S1_v50_patrol, town03_p159_S3_v50_prius, town03_p54_S1_v50_model3, town03_p54_S2_v50_prius, town03_p54_S3_v50_patrol, town10hd_p33_S1_v50_cooper_s, town10hd_p33_S2_v50_cooper_s, town10hd_p33_S2_v50_patrol, town10hd_p64_S1_v50_model3, town10hd_p64_S1_v50_patrol, town10hd_p64_S1_v50_prius, town10hd_p64_S2_v50_model3, town10hd_p64_S2_v50_prius, town10hd_p99_S1_v50_cooper_s, town10hd_p99_S1_v50_patrol, town10hd_p99_S3_v50_patrol, town05_p120_S1_v50_cooper_s, town05_p120_S1_v50_model3, town05_p120_S1_v50_patrol, town05_p120_S2_v50_cooper_s, town05_p120_S2_v50_model3, town05_p120_S2_v50_patrol, town05_p120_S3_v50_model3, town05_p120_S3_v50_patrol, town05_p120_S3_v50_prius, town05_p182_S2_v50_cooper_s, town05_p300_S1_v50_cooper_s, town05_p300_S1_v50_model3, town05_p300_S2_v50_cooper_s, town05_p300_S2_v50_model3, town05_p300_S2_v50_patrol, town05_p300_S3_v50_cooper_s, town05_p300_S3_v50_model3, town05_p63_S1_v50_cooper_s, town05_p63_S1_v50_model3, town05_p63_S1_v50_prius, town05_p63_S2_v50_cooper_s, town05_p63_S2_v50_model3, town05_p63_S2_v50_patrol, town01_p102_S1_v50_patrol, town01_p102_S3_v50_cooper_s, town01_p14_S1_v50_cooper_s, town01_p14_S2_v50_patrol, town01_p14_S3_v50_model3, town01_p14_S3_v50_prius, town01_p154_S1_v50_model3, town01_p53_S1_v50_model3, town01_p53_S1_v50_patrol, town01_p53_S1_v50_prius, town01_p53_S2_v50_model3, town01_p53_S2_v50_prius, town01_p53_S3_v50_cooper_s, town01_p53_S3_v50_model3, town01_p53_S3_v50_patrol, town01_p53_S3_v50_prius
