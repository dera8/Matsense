# Tests as fixed in ANALYSIS_PLAN.md

Primary family: 20 tests; manipulation checks: 30 tests. Smallest attainable p with 10 pairs: 0.0020.

## Primary family

|   scenario_id | condition   | a        | b        |   n_pairs |   median_a |   median_b |   median_diff |      p |   p_holm_family | significant   |
|--------------:|:------------|:---------|:---------|----------:|-----------:|-----------:|--------------:|-------:|----------------:|:--------------|
|            05 | nominal     | matsense | uniform  |        10 |     3.0059 |     3.1578 |       -0.1565 | 0.002  |          0.0391 | True          |
|            05 | nominal     | matsense | shuffled |        10 |     3.0059 |     3.0118 |       -0.0276 | 0.0371 |          0.6309 | False         |
|            05 | rain        | matsense | uniform  |        10 |     2.5059 |     3.113  |       -0.5773 | 0.002  |          0.0391 | True          |
|            05 | rain        | matsense | shuffled |        10 |     2.5059 |     2.6955 |       -0.156  | 0.0137 |          0.2461 | False         |
|            09 | nominal     | matsense | uniform  |        10 |     0.7145 |     0.6839 |        0.0238 | 0.1055 |          1      | False         |
|            09 | nominal     | matsense | shuffled |        10 |     0.7145 |     0.7137 |        0.0065 | 0.4316 |          1      | False         |
|            09 | rain        | matsense | uniform  |        10 |     0.7295 |     0.6767 |        0.0493 | 0.1309 |          1      | False         |
|            09 | rain        | matsense | shuffled |        10 |     0.7295 |     0.7156 |        0.0279 | 0.375  |          1      | False         |
|            15 | nominal     | matsense | uniform  |        10 |     0.6596 |     0.666  |       -0.0242 | 0.5566 |          1      | False         |
|            15 | nominal     | matsense | shuffled |        10 |     0.6596 |     0.6541 |       -0.0129 | 1      |          1      | False         |
|            15 | rain        | matsense | uniform  |        10 |     0.6561 |     0.8985 |       -0.2197 | 0.2324 |          1      | False         |
|            15 | rain        | matsense | shuffled |        10 |     0.6561 |     0.6578 |        0.011  | 0.3223 |          1      | False         |
|            16 | nominal     | matsense | uniform  |        10 |     0.4016 |     0.5868 |       -0.1773 | 0.4316 |          1      | False         |
|            16 | nominal     | matsense | shuffled |        10 |     0.4016 |     0.5144 |        0.011  | 1      |          1      | False         |
|            16 | rain        | matsense | uniform  |        10 |     0.6425 |     0.4992 |        0.1276 | 0.0371 |          0.6309 | False         |
|            16 | rain        | matsense | shuffled |        10 |     0.6425 |     0.5544 |        0.0749 | 0.084  |          1      | False         |
|            18 | nominal     | matsense | uniform  |        10 |     0.6684 |     1.1439 |       -0.3328 | 0.1602 |          1      | False         |
|            18 | nominal     | matsense | shuffled |        10 |     0.6684 |     0.8926 |       -0.2272 | 0.0371 |          0.6309 | False         |
|            18 | rain        | matsense | uniform  |        10 |     0.7887 |     1.459  |       -0.5816 | 0.0488 |          0.6836 | False         |
|            18 | rain        | matsense | shuffled |        10 |     0.7887 |     1.05   |       -0.1804 | 0.3223 |          1      | False         |

## Manipulation checks

|   scenario_id | condition   | a        | b     |   n_pairs |   median_a |   median_b |   median_diff |      p |   p_holm_family | significant   |
|--------------:|:------------|:---------|:------|----------:|-----------:|-----------:|--------------:|-------:|----------------:|:--------------|
|            05 | nominal     | matsense | noise |        10 |     3.0059 |     0.6156 |        2.377  | 0.002  |          0.0586 | False         |
|            05 | nominal     | uniform  | noise |        10 |     3.1578 |     0.6156 |        2.5546 | 0.002  |          0.0586 | False         |
|            05 | nominal     | shuffled | noise |        10 |     3.0118 |     0.6156 |        2.4123 | 0.002  |          0.0586 | False         |
|            05 | rain        | matsense | noise |        10 |     2.5059 |     0.6199 |        1.922  | 0.002  |          0.0586 | False         |
|            05 | rain        | uniform  | noise |        10 |     3.113  |     0.6199 |        2.4593 | 0.002  |          0.0586 | False         |
|            05 | rain        | shuffled | noise |        10 |     2.6955 |     0.6199 |        2.0294 | 0.002  |          0.0586 | False         |
|            09 | nominal     | matsense | noise |        10 |     0.7145 |     0.5619 |        0.1649 | 0.002  |          0.0586 | False         |
|            09 | nominal     | uniform  | noise |        10 |     0.6839 |     0.5619 |        0.1159 | 0.0039 |          0.0859 | False         |
|            09 | nominal     | shuffled | noise |        10 |     0.7137 |     0.5619 |        0.1874 | 0.0059 |          0.1113 | False         |
|            09 | rain        | matsense | noise |        10 |     0.7295 |     0.6027 |        0.1348 | 0.0039 |          0.0859 | False         |
|            09 | rain        | uniform  | noise |        10 |     0.6767 |     0.6027 |        0.0632 | 0.0039 |          0.0859 | False         |
|            09 | rain        | shuffled | noise |        10 |     0.7156 |     0.6027 |        0.1037 | 0.002  |          0.0586 | False         |
|            15 | nominal     | matsense | noise |        10 |     0.6596 |     0.6403 |        0.0237 | 0.375  |          1      | False         |
|            15 | nominal     | uniform  | noise |        10 |     0.666  |     0.6403 |        0.0187 | 0.2754 |          1      | False         |
|            15 | nominal     | shuffled | noise |        10 |     0.6541 |     0.6403 |       -0.0042 | 1      |          1      | False         |
|            15 | rain        | matsense | noise |        10 |     0.6561 |     0.6271 |        0.0157 | 0.2324 |          1      | False         |
|            15 | rain        | uniform  | noise |        10 |     0.8985 |     0.6271 |        0.2867 | 0.0273 |          0.4375 | False         |
|            15 | rain        | shuffled | noise |        10 |     0.6578 |     0.6271 |        0.0396 | 0.084  |          1      | False         |
|            16 | nominal     | matsense | noise |        10 |     0.4016 |     0.363  |        0.046  | 0.3223 |          1      | False         |
|            16 | nominal     | uniform  | noise |        10 |     0.5868 |     0.363  |        0.1724 | 0.0273 |          0.4375 | False         |
|            16 | nominal     | shuffled | noise |        10 |     0.5144 |     0.363  |        0.0485 | 0.1934 |          1      | False         |
|            16 | rain        | matsense | noise |        10 |     0.6425 |     0.4169 |        0.2302 | 0.0098 |          0.1758 | False         |
|            16 | rain        | uniform  | noise |        10 |     0.4992 |     0.4169 |        0.101  | 0.0098 |          0.1758 | False         |
|            16 | rain        | shuffled | noise |        10 |     0.5544 |     0.4169 |        0.1217 | 0.0645 |          0.9023 | False         |
|            18 | nominal     | matsense | noise |        10 |     0.6684 |     0.5192 |        0.0495 | 1      |          1      | False         |
|            18 | nominal     | uniform  | noise |        10 |     1.1439 |     0.5192 |        0.4403 | 0.0645 |          0.9023 | False         |
|            18 | nominal     | shuffled | noise |        10 |     0.8926 |     0.5192 |        0.1997 | 0.1602 |          1      | False         |
|            18 | rain        | matsense | noise |        10 |     0.7887 |     1.1179 |       -0.1484 | 0.4922 |          1      | False         |
|            18 | rain        | uniform  | noise |        10 |     1.459  |     1.1179 |        0.2719 | 0.2324 |          1      | False         |
|            18 | rain        | shuffled | noise |        10 |     1.05   |     1.1179 |       -0.0389 | 0.8457 |          1      | False         |
