# Campaign matsense_camzero_2026-10

Completed runs: 200 of 200. Agent: lav_lav. Profile: e3f9708d9949. Code: 1965ab803c39.

## Frechet distance to the block's unmodified run (m)

`noise` is the second unmodified run of the block: the reference every effect has to exceed.

|                               |   count |    25% |    50% |    75% |
|:------------------------------|--------:|-------:|-------:|-------:|
| ('05', 'nominal', 'matsense') |      10 | 15.958 | 16.653 | 17.211 |
| ('05', 'nominal', 'noise')    |      10 |  0.929 |  2.2   |  2.975 |
| ('05', 'nominal', 'shuffled') |      10 | 11.565 | 13.257 | 14.283 |
| ('05', 'nominal', 'uniform')  |      10 | 22.867 | 24.451 | 24.754 |
| ('05', 'rain', 'matsense')    |      10 | 44.916 | 48.111 | 48.664 |
| ('05', 'rain', 'noise')       |      10 |  1.154 |  2.499 | 30.777 |
| ('05', 'rain', 'shuffled')    |      10 | 16.328 | 18.447 | 24.87  |
| ('05', 'rain', 'uniform')     |      10 | 17.073 | 19.162 | 27.04  |
| ('09', 'nominal', 'matsense') |      10 | 26.543 | 26.842 | 27.225 |
| ('09', 'nominal', 'noise')    |      10 |  0.604 |  0.651 |  0.827 |
| ('09', 'nominal', 'shuffled') |      10 | 26.7   | 27.047 | 27.31  |
| ('09', 'nominal', 'uniform')  |      10 |  2.71  |  3.024 |  3.445 |
| ('09', 'rain', 'matsense')    |      10 | 26.916 | 27.331 | 27.486 |
| ('09', 'rain', 'noise')       |      10 |  0.569 |  0.654 |  0.722 |
| ('09', 'rain', 'shuffled')    |      10 | 27.532 | 27.889 | 28.174 |
| ('09', 'rain', 'uniform')     |      10 | 17.876 | 24.549 | 26.417 |

## Paired tests (Wilcoxon, Holm over all rows)

`min_attainable_p` is the smallest p a Wilcoxon test can give with that many pairs: if it is above 0.05 the cell cannot reach significance by design.

|   scenario_id | condition   | a        | b        |   n_pairs |   median_a |   median_b |   median_diff |      p |   min_attainable_p |   p_holm | significant   |
|--------------:|:------------|:---------|:---------|----------:|-----------:|-----------:|--------------:|-------:|-------------------:|---------:|:--------------|
|            05 | nominal     | matsense | uniform  |        10 |    16.6534 |    24.4513 |       -8.4005 | 0.0137 |              0.002 |   0.0684 | False         |
|            05 | nominal     | matsense | shuffled |        10 |    16.6534 |    13.2572 |        3.239  | 0.1602 |              0.002 |   0.6406 | False         |
|            05 | nominal     | matsense | noise    |        10 |    16.6534 |     2.1995 |       14.236  | 0.0039 |              0.002 |   0.0391 | True          |
|            05 | nominal     | uniform  | noise    |        10 |    24.4513 |     2.1995 |       22.5585 | 0.002  |              0.002 |   0.0391 | True          |
|            05 | nominal     | shuffled | noise    |        10 |    13.2572 |     2.1995 |       12.0939 | 0.0039 |              0.002 |   0.0391 | True          |
|            05 | rain        | matsense | uniform  |        10 |    48.1106 |    19.1617 |       26.8586 | 0.002  |              0.002 |   0.0391 | True          |
|            05 | rain        | matsense | shuffled |        10 |    48.1106 |    18.4474 |       29.8654 | 0.002  |              0.002 |   0.0391 | True          |
|            05 | rain        | matsense | noise    |        10 |    48.1106 |     2.4991 |       46.6444 | 0.0098 |              0.002 |   0.0586 | False         |
|            05 | rain        | uniform  | noise    |        10 |    19.1617 |     2.4991 |       15.471  | 0.375  |              0.002 |   0.75   | False         |
|            05 | rain        | shuffled | noise    |        10 |    18.4474 |     2.4991 |       15.6621 | 0.2324 |              0.002 |   0.6973 | False         |
|            09 | nominal     | matsense | uniform  |        10 |    26.8416 |     3.0236 |       23.846  | 0.002  |              0.002 |   0.0391 | True          |
|            09 | nominal     | matsense | shuffled |        10 |    26.8416 |    27.0469 |       -0.2248 | 0.375  |              0.002 |   0.75   | False         |
|            09 | nominal     | matsense | noise    |        10 |    26.8416 |     0.6506 |       26.1958 | 0.002  |              0.002 |   0.0391 | True          |
|            09 | nominal     | uniform  | noise    |        10 |     3.0236 |     0.6506 |        2.3569 | 0.0059 |              0.002 |   0.0469 | True          |
|            09 | nominal     | shuffled | noise    |        10 |    27.0469 |     0.6506 |       26.3395 | 0.002  |              0.002 |   0.0391 | True          |
|            09 | rain        | matsense | uniform  |        10 |    27.3307 |    24.5488 |        2.8673 | 0.0059 |              0.002 |   0.0469 | True          |
|            09 | rain        | matsense | shuffled |        10 |    27.3307 |    27.8893 |       -0.6529 | 0.002  |              0.002 |   0.0391 | True          |
|            09 | rain        | matsense | noise    |        10 |    27.3307 |     0.6536 |       26.5657 | 0.002  |              0.002 |   0.0391 | True          |
|            09 | rain        | uniform  | noise    |        10 |    24.5488 |     0.6536 |       23.6887 | 0.002  |              0.002 |   0.0391 | True          |
|            09 | rain        | shuffled | noise    |        10 |    27.8893 |     0.6536 |       27.1278 | 0.002  |              0.002 |   0.0391 | True          |

## Termination counts

|                                         |   route_completed |   route_deviation |   stationary |
|:----------------------------------------|------------------:|------------------:|-------------:|
| ('05', 'nominal', 'matsense')           |                 0 |                10 |            0 |
| ('05', 'nominal', 'shuffled')           |                 0 |                10 |            0 |
| ('05', 'nominal', 'uniform')            |                 0 |                10 |            0 |
| ('05', 'nominal', 'unmodified')         |                 0 |                10 |            0 |
| ('05', 'nominal', 'unmodified(repeat)') |                 0 |                10 |            0 |
| ('05', 'rain', 'matsense')              |                 8 |                 2 |            0 |
| ('05', 'rain', 'shuffled')              |                 0 |                10 |            0 |
| ('05', 'rain', 'uniform')               |                 0 |                 9 |            1 |
| ('05', 'rain', 'unmodified')            |                 0 |                10 |            0 |
| ('05', 'rain', 'unmodified(repeat)')    |                 1 |                 9 |            0 |
| ('09', 'nominal', 'matsense')           |                 0 |                 0 |           10 |
| ('09', 'nominal', 'shuffled')           |                 0 |                 0 |           10 |
| ('09', 'nominal', 'uniform')            |                 0 |                 0 |           10 |
| ('09', 'nominal', 'unmodified')         |                 0 |                 0 |           10 |
| ('09', 'nominal', 'unmodified(repeat)') |                 0 |                 0 |           10 |
| ('09', 'rain', 'matsense')              |                 0 |                 0 |           10 |
| ('09', 'rain', 'shuffled')              |                 0 |                 0 |           10 |
| ('09', 'rain', 'uniform')               |                 0 |                 0 |           10 |
| ('09', 'rain', 'unmodified')            |                 0 |                 0 |           10 |
| ('09', 'rain', 'unmodified(repeat)')    |                 0 |                 0 |           10 |

## Medians of the run metrics

|                                         |   completion |   cross_track_mean |   steer_jitter |   peak_decel |   min_ttc |   n_collisions |   drop_frac_mean |   unmatched_frac |   unmapped_frac |   level_ratio_mean |   hook_ms_p95 |
|:----------------------------------------|-------------:|-------------------:|---------------:|-------------:|----------:|---------------:|-----------------:|-----------------:|----------------:|-------------------:|--------------:|
| ('05', 'nominal', 'matsense')           |        0.566 |              1.668 |          0.017 |        3.87  |     3.617 |              0 |            0     |                0 |           0.027 |              0.682 |        39.498 |
| ('05', 'nominal', 'shuffled')           |        0.716 |              1.9   |          0.017 |        4.299 |     1.806 |              0 |            0     |                0 |           0.03  |              0.679 |        40.72  |
| ('05', 'nominal', 'uniform')            |        0.809 |              1.274 |          0.015 |        4.007 |     1.84  |              0 |            0     |                0 |           0.033 |              0.682 |        40.56  |
| ('05', 'nominal', 'unmodified')         |        0.652 |              2.472 |          0.015 |        5.109 |     1.748 |              0 |            0     |                0 |           0.032 |              1     |        38.943 |
| ('05', 'nominal', 'unmodified(repeat)') |        0.647 |              2.516 |          0.015 |        4.921 |     1.718 |              0 |            0     |                0 |           0.031 |              1     |        37.637 |
| ('05', 'rain', 'matsense')              |        0.986 |              0.866 |          0.018 |        4.272 |     2.011 |              0 |            0.032 |                0 |           0.033 |              0.648 |        39.32  |
| ('05', 'rain', 'shuffled')              |        0.756 |              1.461 |          0.017 |        4.08  |     1.861 |              0 |            0.033 |                0 |           0.031 |              0.647 |        40.824 |
| ('05', 'rain', 'uniform')               |        0.771 |              1.146 |          0.016 |        7.556 |     1.721 |              0 |            0.032 |                0 |           0.031 |              0.648 |        39.655 |
| ('05', 'rain', 'unmodified')            |        0.649 |              2.481 |          0.014 |        4.903 |     1.715 |              0 |            0     |                0 |           0.032 |              1     |        38.09  |
| ('05', 'rain', 'unmodified(repeat)')    |        0.644 |              2.503 |          0.014 |        5.57  |     1.796 |              0 |            0     |                0 |           0.031 |              1     |        38.071 |
| ('09', 'nominal', 'matsense')           |        0.249 |              0.247 |          0.012 |       14.424 |     1.608 |              0 |            0     |                0 |           0.109 |              0.698 |        38.518 |
| ('09', 'nominal', 'shuffled')           |        0.247 |              0.383 |          0.011 |       15.802 |     1.491 |              0 |            0     |                0 |           0.106 |              0.694 |        37.885 |
| ('09', 'nominal', 'uniform')            |        0.421 |              0.239 |          0.011 |        7.51  |     0.538 |              0 |            0     |                0 |           0.113 |              0.708 |        40.206 |
| ('09', 'nominal', 'unmodified')         |        0.444 |              0.321 |          0.01  |        5.455 |     0.553 |              0 |            0     |                0 |           0.115 |              1     |        37.25  |
| ('09', 'nominal', 'unmodified(repeat)') |        0.443 |              0.316 |          0.011 |        5.106 |     0.546 |              0 |            0     |                0 |           0.115 |              1     |        36.229 |
| ('09', 'rain', 'matsense')              |        0.247 |              0.293 |          0.013 |       15.689 |     1.524 |              0 |            0.03  |                0 |           0.108 |              0.668 |        38.322 |
| ('09', 'rain', 'shuffled')              |        0.245 |              0.761 |          0.013 |       15.854 |     1.566 |              0 |            0.031 |                0 |           0.102 |              0.658 |        39.486 |
| ('09', 'rain', 'uniform')               |        0.269 |              0.225 |          0.012 |       12.015 |     1.482 |              0 |            0.029 |                0 |           0.111 |              0.677 |        38.047 |
| ('09', 'rain', 'unmodified')            |        0.444 |              0.318 |          0.011 |        5.187 |     0.538 |              0 |            0     |                0 |           0.115 |              1     |        37.414 |
| ('09', 'rain', 'unmodified(repeat)')    |        0.444 |              0.318 |          0.011 |        5.194 |     0.55  |              0 |            0     |                0 |           0.115 |              1     |        37.444 |
