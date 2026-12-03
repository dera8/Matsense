# Tests as fixed in ANALYSIS_PLAN.md

Primary family: 20 tests; manipulation checks: 30 tests. Smallest attainable p with 10 pairs: 0.0020.

## Primary family

|   scenario_id | condition   | a        | b        |   n_pairs |   median_a |   median_b |   median_diff |      p |   p_holm_family | significant   |
|--------------:|:------------|:---------|:---------|----------:|-----------:|-----------:|--------------:|-------:|----------------:|:--------------|
|            05 | nominal     | matsense | uniform  |        10 |     0.7031 |     0.6407 |        0.0446 | 0.5566 |               1 | False         |
|            05 | nominal     | matsense | shuffled |        10 |     0.7031 |     0.6494 |        0.1395 | 0.2754 |               1 | False         |
|            05 | rain        | matsense | uniform  |        10 |     0.7815 |     0.6316 |       -0.0182 | 1      |               1 | False         |
|            05 | rain        | matsense | shuffled |        10 |     0.7815 |     0.4187 |       -0.0069 | 0.5566 |               1 | False         |
|            09 | nominal     | matsense | uniform  |        10 |     0.5686 |     0.567  |       -0.0185 | 0.7695 |               1 | False         |
|            09 | nominal     | matsense | shuffled |        10 |     0.5686 |     0.5781 |       -0.0126 | 0.625  |               1 | False         |
|            09 | rain        | matsense | uniform  |        10 |     0.5477 |     0.571  |       -0.0002 | 0.6953 |               1 | False         |
|            09 | rain        | matsense | shuffled |        10 |     0.5477 |     0.5565 |       -0.0201 | 0.7695 |               1 | False         |
|            15 | nominal     | matsense | uniform  |        10 |     0.56   |     0.605  |       -0.0114 | 0.9219 |               1 | False         |
|            15 | nominal     | matsense | shuffled |        10 |     0.56   |     0.3985 |        0.0815 | 0.1309 |               1 | False         |
|            15 | rain        | matsense | uniform  |        10 |     0.4621 |     0.3966 |        0.0072 | 0.6953 |               1 | False         |
|            15 | rain        | matsense | shuffled |        10 |     0.4621 |     0.5525 |       -0.0871 | 0.1602 |               1 | False         |
|            16 | nominal     | matsense | uniform  |        10 |     0.4921 |     0.5715 |       -0.0468 | 0.2754 |               1 | False         |
|            16 | nominal     | matsense | shuffled |        10 |     0.4921 |     0.65   |       -0.1375 | 0.375  |               1 | False         |
|            16 | rain        | matsense | uniform  |        10 |     0.5205 |     0.6202 |       -0.125  | 0.1602 |               1 | False         |
|            16 | rain        | matsense | shuffled |        10 |     0.5205 |     0.567  |       -0.0395 | 0.5566 |               1 | False         |
|            18 | nominal     | matsense | uniform  |        10 |     0.3861 |     0.4339 |       -0.0209 | 0.3223 |               1 | False         |
|            18 | nominal     | matsense | shuffled |        10 |     0.3861 |     0.404  |       -0.0409 | 0.5566 |               1 | False         |
|            18 | rain        | matsense | uniform  |        10 |     0.232  |     0.4576 |        0.009  | 0.5566 |               1 | False         |
|            18 | rain        | matsense | shuffled |        10 |     0.232  |     0.3862 |       -0.0135 | 0.375  |               1 | False         |

## Manipulation checks

|   scenario_id | condition   | a        | b     |   n_pairs |   median_a |   median_b |   median_diff |      p |   p_holm_family | significant   |
|--------------:|:------------|:---------|:------|----------:|-----------:|-----------:|--------------:|-------:|----------------:|:--------------|
|            05 | nominal     | matsense | noise |        10 |     0.7031 |     0.7909 |       -0.1583 | 0.7695 |          1      | False         |
|            05 | nominal     | uniform  | noise |        10 |     0.6407 |     0.7909 |       -0.0459 | 0.7695 |          1      | False         |
|            05 | nominal     | shuffled | noise |        10 |     0.6494 |     0.7909 |       -0.0162 | 0.5566 |          1      | False         |
|            05 | rain        | matsense | noise |        10 |     0.7815 |     0.4725 |        0.0086 | 0.5566 |          1      | False         |
|            05 | rain        | uniform  | noise |        10 |     0.6316 |     0.4725 |        0.0425 | 0.6953 |          1      | False         |
|            05 | rain        | shuffled | noise |        10 |     0.4187 |     0.4725 |       -0.0183 | 0.5566 |          1      | False         |
|            09 | nominal     | matsense | noise |        10 |     0.5686 |     0.5778 |       -0.0265 | 0.8457 |          1      | False         |
|            09 | nominal     | uniform  | noise |        10 |     0.567  |     0.5778 |       -0.008  | 0.8457 |          1      | False         |
|            09 | nominal     | shuffled | noise |        10 |     0.5781 |     0.5778 |       -0.0068 | 0.9219 |          1      | False         |
|            09 | rain        | matsense | noise |        10 |     0.5477 |     0.5912 |       -0.0365 | 0.1934 |          1      | False         |
|            09 | rain        | uniform  | noise |        10 |     0.571  |     0.5912 |       -0.0496 | 0.1309 |          1      | False         |
|            09 | rain        | shuffled | noise |        10 |     0.5565 |     0.5912 |       -0.031  | 0.0273 |          0.8203 | False         |
|            15 | nominal     | matsense | noise |        10 |     0.56   |     0.5145 |        0.0056 | 0.9219 |          1      | False         |
|            15 | nominal     | uniform  | noise |        10 |     0.605  |     0.5145 |       -0.0095 | 0.9219 |          1      | False         |
|            15 | nominal     | shuffled | noise |        10 |     0.3985 |     0.5145 |       -0.0414 | 0.1055 |          1      | False         |
|            15 | rain        | matsense | noise |        10 |     0.4621 |     0.518  |       -0.0075 | 0.7695 |          1      | False         |
|            15 | rain        | uniform  | noise |        10 |     0.3966 |     0.518  |       -0.0398 | 0.375  |          1      | False         |
|            15 | rain        | shuffled | noise |        10 |     0.5525 |     0.518  |        0.0558 | 0.1934 |          1      | False         |
|            16 | nominal     | matsense | noise |        10 |     0.4921 |     0.5132 |       -0.0715 | 0.375  |          1      | False         |
|            16 | nominal     | uniform  | noise |        10 |     0.5715 |     0.5132 |        0.0101 | 0.3223 |          1      | False         |
|            16 | nominal     | shuffled | noise |        10 |     0.65   |     0.5132 |        0.0479 | 0.625  |          1      | False         |
|            16 | rain        | matsense | noise |        10 |     0.5205 |     0.425  |        0.0676 | 0.1602 |          1      | False         |
|            16 | rain        | uniform  | noise |        10 |     0.6202 |     0.425  |        0.205  | 0.1055 |          1      | False         |
|            16 | rain        | shuffled | noise |        10 |     0.567  |     0.425  |        0.1296 | 0.2324 |          1      | False         |
|            18 | nominal     | matsense | noise |        10 |     0.3861 |     0.4383 |       -0.1022 | 0.3223 |          1      | False         |
|            18 | nominal     | uniform  | noise |        10 |     0.4339 |     0.4383 |       -0.051  | 0.625  |          1      | False         |
|            18 | nominal     | shuffled | noise |        10 |     0.404  |     0.4383 |       -0.063  | 0.3223 |          1      | False         |
|            18 | rain        | matsense | noise |        10 |     0.232  |     0.1825 |        0.032  | 1      |          1      | False         |
|            18 | rain        | uniform  | noise |        10 |     0.4576 |     0.1825 |       -0.004  | 1      |          1      | False         |
|            18 | rain        | shuffled | noise |        10 |     0.3862 |     0.1825 |        0.0496 | 0.6953 |          1      | False         |
