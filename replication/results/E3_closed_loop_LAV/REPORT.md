# Campaign matsense_closedloop_2026-10

Completed runs: 500 of 500. Agent: lav_lav. Profile: e3f9708d9949. Code: 1965ab803c39.

## Frechet distance to the block's unmodified run (m)

`noise` is the second unmodified run of the block: the reference every effect has to exceed.

|                               |   count |   25% |   50% |   75% |
|:------------------------------|--------:|------:|------:|------:|
| ('05', 'nominal', 'matsense') |      10 | 2.994 | 3.006 | 3.015 |
| ('05', 'nominal', 'noise')    |      10 | 0.505 | 0.616 | 0.669 |
| ('05', 'nominal', 'shuffled') |      10 | 3.002 | 3.012 | 3.041 |
| ('05', 'nominal', 'uniform')  |      10 | 3.135 | 3.158 | 3.172 |
| ('05', 'rain', 'matsense')    |      10 | 2.487 | 2.506 | 2.548 |
| ('05', 'rain', 'noise')       |      10 | 0.524 | 0.62  | 0.701 |
| ('05', 'rain', 'shuffled')    |      10 | 2.652 | 2.696 | 2.761 |
| ('05', 'rain', 'uniform')     |      10 | 3.055 | 3.113 | 3.144 |
| ('09', 'nominal', 'matsense') |      10 | 0.694 | 0.715 | 0.736 |
| ('09', 'nominal', 'noise')    |      10 | 0.49  | 0.562 | 0.607 |
| ('09', 'nominal', 'shuffled') |      10 | 0.662 | 0.714 | 0.731 |
| ('09', 'nominal', 'uniform')  |      10 | 0.654 | 0.684 | 0.721 |
| ('09', 'rain', 'matsense')    |      10 | 0.689 | 0.73  | 0.782 |
| ('09', 'rain', 'noise')       |      10 | 0.581 | 0.603 | 0.627 |
| ('09', 'rain', 'shuffled')    |      10 | 0.681 | 0.716 | 0.727 |
| ('09', 'rain', 'uniform')     |      10 | 0.62  | 0.677 | 0.737 |
| ('15', 'nominal', 'matsense') |      10 | 0.631 | 0.66  | 0.686 |
| ('15', 'nominal', 'noise')    |      10 | 0.63  | 0.64  | 0.657 |
| ('15', 'nominal', 'shuffled') |      10 | 0.622 | 0.654 | 0.684 |
| ('15', 'nominal', 'uniform')  |      10 | 0.654 | 0.666 | 0.907 |
| ('15', 'rain', 'matsense')    |      10 | 0.644 | 0.656 | 0.87  |
| ('15', 'rain', 'noise')       |      10 | 0.613 | 0.627 | 0.651 |
| ('15', 'rain', 'shuffled')    |      10 | 0.649 | 0.658 | 0.733 |
| ('15', 'rain', 'uniform')     |      10 | 0.808 | 0.899 | 1.068 |
| ('16', 'nominal', 'matsense') |      10 | 0.345 | 0.402 | 0.603 |
| ('16', 'nominal', 'noise')    |      10 | 0.339 | 0.363 | 0.441 |
| ('16', 'nominal', 'shuffled') |      10 | 0.363 | 0.514 | 0.578 |
| ('16', 'nominal', 'uniform')  |      10 | 0.501 | 0.587 | 0.603 |
| ('16', 'rain', 'matsense')    |      10 | 0.546 | 0.643 | 0.66  |
| ('16', 'rain', 'noise')       |      10 | 0.336 | 0.417 | 0.493 |
| ('16', 'rain', 'shuffled')    |      10 | 0.438 | 0.554 | 0.603 |
| ('16', 'rain', 'uniform')     |      10 | 0.385 | 0.499 | 0.588 |
| ('18', 'nominal', 'matsense') |      10 | 0.477 | 0.668 | 0.767 |
| ('18', 'nominal', 'noise')    |      10 | 0.36  | 0.519 | 0.955 |
| ('18', 'nominal', 'shuffled') |      10 | 0.624 | 0.893 | 1.085 |
| ('18', 'nominal', 'uniform')  |      10 | 0.693 | 1.144 | 1.505 |
| ('18', 'rain', 'matsense')    |      10 | 0.636 | 0.789 | 0.952 |
| ('18', 'rain', 'noise')       |      10 | 0.313 | 1.118 | 1.72  |
| ('18', 'rain', 'shuffled')    |      10 | 0.938 | 1.05  | 1.22  |
| ('18', 'rain', 'uniform')     |      10 | 0.921 | 1.459 | 1.884 |

## Paired tests (Wilcoxon, Holm over all rows)

`min_attainable_p` is the smallest p a Wilcoxon test can give with that many pairs: if it is above 0.05 the cell cannot reach significance by design.

|   scenario_id | condition   | a        | b        |   n_pairs |   median_a |   median_b |   median_diff |      p |   min_attainable_p |   p_holm | significant   |
|--------------:|:------------|:---------|:---------|----------:|-----------:|-----------:|--------------:|-------:|-------------------:|---------:|:--------------|
|            05 | nominal     | matsense | uniform  |        10 |     3.0059 |     3.1578 |       -0.1565 | 0.002  |              0.002 |   0.0977 | False         |
|            05 | nominal     | matsense | shuffled |        10 |     3.0059 |     3.0118 |       -0.0276 | 0.0371 |              0.002 |   1      | False         |
|            05 | nominal     | matsense | noise    |        10 |     3.0059 |     0.6156 |        2.377  | 0.002  |              0.002 |   0.0977 | False         |
|            05 | nominal     | uniform  | noise    |        10 |     3.1578 |     0.6156 |        2.5546 | 0.002  |              0.002 |   0.0977 | False         |
|            05 | nominal     | shuffled | noise    |        10 |     3.0118 |     0.6156 |        2.4123 | 0.002  |              0.002 |   0.0977 | False         |
|            05 | rain        | matsense | uniform  |        10 |     2.5059 |     3.113  |       -0.5773 | 0.002  |              0.002 |   0.0977 | False         |
|            05 | rain        | matsense | shuffled |        10 |     2.5059 |     2.6955 |       -0.156  | 0.0137 |              0.002 |   0.4648 | False         |
|            05 | rain        | matsense | noise    |        10 |     2.5059 |     0.6199 |        1.922  | 0.002  |              0.002 |   0.0977 | False         |
|            05 | rain        | uniform  | noise    |        10 |     3.113  |     0.6199 |        2.4593 | 0.002  |              0.002 |   0.0977 | False         |
|            05 | rain        | shuffled | noise    |        10 |     2.6955 |     0.6199 |        2.0294 | 0.002  |              0.002 |   0.0977 | False         |
|            09 | nominal     | matsense | uniform  |        10 |     0.7145 |     0.6839 |        0.0238 | 0.1055 |              0.002 |   1      | False         |
|            09 | nominal     | matsense | shuffled |        10 |     0.7145 |     0.7137 |        0.0065 | 0.4316 |              0.002 |   1      | False         |
|            09 | nominal     | matsense | noise    |        10 |     0.7145 |     0.5619 |        0.1649 | 0.002  |              0.002 |   0.0977 | False         |
|            09 | nominal     | uniform  | noise    |        10 |     0.6839 |     0.5619 |        0.1159 | 0.0039 |              0.002 |   0.1562 | False         |
|            09 | nominal     | shuffled | noise    |        10 |     0.7137 |     0.5619 |        0.1874 | 0.0059 |              0.002 |   0.2168 | False         |
|            09 | rain        | matsense | uniform  |        10 |     0.7295 |     0.6767 |        0.0493 | 0.1309 |              0.002 |   1      | False         |
|            09 | rain        | matsense | shuffled |        10 |     0.7295 |     0.7156 |        0.0279 | 0.375  |              0.002 |   1      | False         |
|            09 | rain        | matsense | noise    |        10 |     0.7295 |     0.6027 |        0.1348 | 0.0039 |              0.002 |   0.1562 | False         |
|            09 | rain        | uniform  | noise    |        10 |     0.6767 |     0.6027 |        0.0632 | 0.0039 |              0.002 |   0.1562 | False         |
|            09 | rain        | shuffled | noise    |        10 |     0.7156 |     0.6027 |        0.1037 | 0.002  |              0.002 |   0.0977 | False         |
|            15 | nominal     | matsense | uniform  |        10 |     0.6596 |     0.666  |       -0.0242 | 0.5566 |              0.002 |   1      | False         |
|            15 | nominal     | matsense | shuffled |        10 |     0.6596 |     0.6541 |       -0.0129 | 1      |              0.002 |   1      | False         |
|            15 | nominal     | matsense | noise    |        10 |     0.6596 |     0.6403 |        0.0237 | 0.375  |              0.002 |   1      | False         |
|            15 | nominal     | uniform  | noise    |        10 |     0.666  |     0.6403 |        0.0187 | 0.2754 |              0.002 |   1      | False         |
|            15 | nominal     | shuffled | noise    |        10 |     0.6541 |     0.6403 |       -0.0042 | 1      |              0.002 |   1      | False         |
|            15 | rain        | matsense | uniform  |        10 |     0.6561 |     0.8985 |       -0.2197 | 0.2324 |              0.002 |   1      | False         |
|            15 | rain        | matsense | shuffled |        10 |     0.6561 |     0.6578 |        0.011  | 0.3223 |              0.002 |   1      | False         |
|            15 | rain        | matsense | noise    |        10 |     0.6561 |     0.6271 |        0.0157 | 0.2324 |              0.002 |   1      | False         |
|            15 | rain        | uniform  | noise    |        10 |     0.8985 |     0.6271 |        0.2867 | 0.0273 |              0.002 |   0.9023 | False         |
|            15 | rain        | shuffled | noise    |        10 |     0.6578 |     0.6271 |        0.0396 | 0.084  |              0.002 |   1      | False         |
|            16 | nominal     | matsense | uniform  |        10 |     0.4016 |     0.5868 |       -0.1773 | 0.4316 |              0.002 |   1      | False         |
|            16 | nominal     | matsense | shuffled |        10 |     0.4016 |     0.5144 |        0.011  | 1      |              0.002 |   1      | False         |
|            16 | nominal     | matsense | noise    |        10 |     0.4016 |     0.363  |        0.046  | 0.3223 |              0.002 |   1      | False         |
|            16 | nominal     | uniform  | noise    |        10 |     0.5868 |     0.363  |        0.1724 | 0.0273 |              0.002 |   0.9023 | False         |
|            16 | nominal     | shuffled | noise    |        10 |     0.5144 |     0.363  |        0.0485 | 0.1934 |              0.002 |   1      | False         |
|            16 | rain        | matsense | uniform  |        10 |     0.6425 |     0.4992 |        0.1276 | 0.0371 |              0.002 |   1      | False         |
|            16 | rain        | matsense | shuffled |        10 |     0.6425 |     0.5544 |        0.0749 | 0.084  |              0.002 |   1      | False         |
|            16 | rain        | matsense | noise    |        10 |     0.6425 |     0.4169 |        0.2302 | 0.0098 |              0.002 |   0.3516 | False         |
|            16 | rain        | uniform  | noise    |        10 |     0.4992 |     0.4169 |        0.101  | 0.0098 |              0.002 |   0.3516 | False         |
|            16 | rain        | shuffled | noise    |        10 |     0.5544 |     0.4169 |        0.1217 | 0.0645 |              0.002 |   1      | False         |
|            18 | nominal     | matsense | uniform  |        10 |     0.6684 |     1.1439 |       -0.3328 | 0.1602 |              0.002 |   1      | False         |
|            18 | nominal     | matsense | shuffled |        10 |     0.6684 |     0.8926 |       -0.2272 | 0.0371 |              0.002 |   1      | False         |
|            18 | nominal     | matsense | noise    |        10 |     0.6684 |     0.5192 |        0.0495 | 1      |              0.002 |   1      | False         |
|            18 | nominal     | uniform  | noise    |        10 |     1.1439 |     0.5192 |        0.4403 | 0.0645 |              0.002 |   1      | False         |
|            18 | nominal     | shuffled | noise    |        10 |     0.8926 |     0.5192 |        0.1997 | 0.1602 |              0.002 |   1      | False         |
|            18 | rain        | matsense | uniform  |        10 |     0.7887 |     1.459  |       -0.5816 | 0.0488 |              0.002 |   1      | False         |
|            18 | rain        | matsense | shuffled |        10 |     0.7887 |     1.05   |       -0.1804 | 0.3223 |              0.002 |   1      | False         |
|            18 | rain        | matsense | noise    |        10 |     0.7887 |     1.1179 |       -0.1484 | 0.4922 |              0.002 |   1      | False         |
|            18 | rain        | uniform  | noise    |        10 |     1.459  |     1.1179 |        0.2719 | 0.2324 |              0.002 |   1      | False         |
|            18 | rain        | shuffled | noise    |        10 |     1.05   |     1.1179 |       -0.0389 | 0.8457 |              0.002 |   1      | False         |

## Termination counts

|                                         |   route_completed |   stationary |
|:----------------------------------------|------------------:|-------------:|
| ('05', 'nominal', 'matsense')           |                10 |            0 |
| ('05', 'nominal', 'shuffled')           |                10 |            0 |
| ('05', 'nominal', 'uniform')            |                10 |            0 |
| ('05', 'nominal', 'unmodified')         |                10 |            0 |
| ('05', 'nominal', 'unmodified(repeat)') |                10 |            0 |
| ('05', 'rain', 'matsense')              |                10 |            0 |
| ('05', 'rain', 'shuffled')              |                10 |            0 |
| ('05', 'rain', 'uniform')               |                10 |            0 |
| ('05', 'rain', 'unmodified')            |                10 |            0 |
| ('05', 'rain', 'unmodified(repeat)')    |                10 |            0 |
| ('09', 'nominal', 'matsense')           |                10 |            0 |
| ('09', 'nominal', 'shuffled')           |                10 |            0 |
| ('09', 'nominal', 'uniform')            |                10 |            0 |
| ('09', 'nominal', 'unmodified')         |                10 |            0 |
| ('09', 'nominal', 'unmodified(repeat)') |                10 |            0 |
| ('09', 'rain', 'matsense')              |                10 |            0 |
| ('09', 'rain', 'shuffled')              |                10 |            0 |
| ('09', 'rain', 'uniform')               |                10 |            0 |
| ('09', 'rain', 'unmodified')            |                10 |            0 |
| ('09', 'rain', 'unmodified(repeat)')    |                10 |            0 |
| ('15', 'nominal', 'matsense')           |                 9 |            1 |
| ('15', 'nominal', 'shuffled')           |                10 |            0 |
| ('15', 'nominal', 'uniform')            |                10 |            0 |
| ('15', 'nominal', 'unmodified')         |                10 |            0 |
| ('15', 'nominal', 'unmodified(repeat)') |                 9 |            1 |
| ('15', 'rain', 'matsense')              |                 9 |            1 |
| ('15', 'rain', 'shuffled')              |                10 |            0 |
| ('15', 'rain', 'uniform')               |                 9 |            1 |
| ('15', 'rain', 'unmodified')            |                 9 |            1 |
| ('15', 'rain', 'unmodified(repeat)')    |                10 |            0 |
| ('16', 'nominal', 'matsense')           |                 0 |           10 |
| ('16', 'nominal', 'shuffled')           |                 0 |           10 |
| ('16', 'nominal', 'uniform')            |                 0 |           10 |
| ('16', 'nominal', 'unmodified')         |                 0 |           10 |
| ('16', 'nominal', 'unmodified(repeat)') |                 0 |           10 |
| ('16', 'rain', 'matsense')              |                 0 |           10 |
| ('16', 'rain', 'shuffled')              |                 0 |           10 |
| ('16', 'rain', 'uniform')               |                 0 |           10 |
| ('16', 'rain', 'unmodified')            |                 0 |           10 |
| ('16', 'rain', 'unmodified(repeat)')    |                 0 |           10 |
| ('18', 'nominal', 'matsense')           |                 0 |           10 |
| ('18', 'nominal', 'shuffled')           |                 0 |           10 |
| ('18', 'nominal', 'uniform')            |                 0 |           10 |
| ('18', 'nominal', 'unmodified')         |                 0 |           10 |
| ('18', 'nominal', 'unmodified(repeat)') |                 0 |           10 |
| ('18', 'rain', 'matsense')              |                 0 |           10 |
| ('18', 'rain', 'shuffled')              |                 0 |           10 |
| ('18', 'rain', 'uniform')               |                 0 |           10 |
| ('18', 'rain', 'unmodified')            |                 0 |           10 |
| ('18', 'rain', 'unmodified(repeat)')    |                 0 |           10 |

## Medians of the run metrics

|                                         |   completion |   cross_track_mean |   steer_jitter |   peak_decel |   min_ttc |   n_collisions |   drop_frac_mean |   unmatched_frac |   unmapped_frac |   level_ratio_mean |   hook_ms_p95 |   safety_margin |
|:----------------------------------------|-------------:|-------------------:|---------------:|-------------:|----------:|---------------:|-----------------:|-----------------:|----------------:|-------------------:|--------------:|----------------:|
| ('05', 'nominal', 'matsense')           |        0.987 |              2.103 |          0.01  |        4.422 |     1.756 |              0 |            0     |                0 |           0.035 |              0.686 |        39.674 |         nan     |
| ('05', 'nominal', 'shuffled')           |        0.987 |              2.082 |          0.01  |        4.91  |     1.577 |              0 |            0     |                0 |           0.035 |              0.686 |        41.439 |         nan     |
| ('05', 'nominal', 'uniform')            |        0.987 |              1.502 |          0.006 |        8.675 |     1.807 |              0 |            0     |                0 |           0.035 |              0.684 |        39.598 |         nan     |
| ('05', 'nominal', 'unmodified')         |        0.987 |              0.34  |          0.005 |        7.914 |     1.812 |              0 |            0     |                0 |           0.034 |              1     |        37.894 |         nan     |
| ('05', 'nominal', 'unmodified(repeat)') |        0.986 |              0.335 |          0.005 |        6.829 |     1.818 |              0 |            0     |                0 |           0.034 |              1     |        38.41  |         nan     |
| ('05', 'rain', 'matsense')              |        0.987 |              1.953 |          0.013 |        4.83  |     3.509 |              0 |            0.032 |                0 |           0.035 |              0.655 |        39.431 |         nan     |
| ('05', 'rain', 'shuffled')              |        0.987 |              2.01  |          0.011 |        4.616 |     2.607 |              0 |            0.032 |                0 |           0.035 |              0.654 |        41.199 |         nan     |
| ('05', 'rain', 'uniform')               |        0.987 |              1.477 |          0.007 |        7.518 |     1.736 |              0 |            0.032 |                0 |           0.035 |              0.653 |        39.304 |         nan     |
| ('05', 'rain', 'unmodified')            |        0.987 |              0.339 |          0.005 |        5.385 |     1.804 |              0 |            0     |                0 |           0.034 |              1     |        37.976 |         nan     |
| ('05', 'rain', 'unmodified(repeat)')    |        0.987 |              0.338 |          0.005 |        6.456 |     1.731 |              0 |            0     |                0 |           0.034 |              1     |        38.565 |         nan     |
| ('09', 'nominal', 'matsense')           |        0.986 |              0.288 |          0.005 |       17.904 |     0.408 |              0 |            0     |                0 |           0.122 |              0.717 |        38.919 |         nan     |
| ('09', 'nominal', 'shuffled')           |        0.986 |              0.309 |          0.004 |       17.951 |     0.406 |              0 |            0     |                0 |           0.122 |              0.717 |        39.703 |         nan     |
| ('09', 'nominal', 'uniform')            |        0.986 |              0.295 |          0.004 |       17.755 |     0.408 |              0 |            0     |                0 |           0.122 |              0.717 |        38.979 |         nan     |
| ('09', 'nominal', 'unmodified')         |        0.986 |              0.192 |          0.004 |       17.756 |     0.396 |              0 |            0     |                0 |           0.12  |              1     |        37.053 |         nan     |
| ('09', 'nominal', 'unmodified(repeat)') |        0.986 |              0.192 |          0.004 |       17.79  |     0.397 |              0 |            0     |                0 |           0.12  |              1     |        37.653 |         nan     |
| ('09', 'rain', 'matsense')              |        0.986 |              0.298 |          0.005 |       17.841 |     0.41  |              0 |            0.028 |                0 |           0.122 |              0.69  |        38.28  |         nan     |
| ('09', 'rain', 'shuffled')              |        0.986 |              0.318 |          0.005 |       17.844 |     0.408 |              0 |            0.028 |                0 |           0.122 |              0.691 |        39.767 |         nan     |
| ('09', 'rain', 'uniform')               |        0.986 |              0.29  |          0.004 |       17.706 |     0.407 |              0 |            0.028 |                0 |           0.122 |              0.691 |        39.085 |         nan     |
| ('09', 'rain', 'unmodified')            |        0.986 |              0.194 |          0.004 |       17.829 |     0.405 |              0 |            0     |                0 |           0.121 |              1     |        36.606 |         nan     |
| ('09', 'rain', 'unmodified(repeat)')    |        0.986 |              0.193 |          0.004 |       17.674 |     0.399 |              0 |            0     |                0 |           0.12  |              1     |        37.294 |         nan     |
| ('15', 'nominal', 'matsense')           |        0.988 |              0.288 |          0.008 |       14.427 |     0.481 |              0 |            0     |                0 |           0.113 |              0.756 |        41.617 |         nan     |
| ('15', 'nominal', 'shuffled')           |        0.988 |              0.28  |          0.008 |       14.427 |     0.447 |              0 |            0     |                0 |           0.114 |              0.756 |        42.512 |         nan     |
| ('15', 'nominal', 'uniform')            |        0.988 |              0.305 |          0.007 |       14.704 |     0.479 |              0 |            0     |                0 |           0.113 |              0.756 |        41.969 |         nan     |
| ('15', 'nominal', 'unmodified')         |        0.988 |              0.315 |          0.006 |       14.289 |     0.479 |              0 |            0     |                0 |           0.112 |              1     |        39.85  |         nan     |
| ('15', 'nominal', 'unmodified(repeat)') |        0.988 |              0.312 |          0.007 |       14.447 |     0.566 |              0 |            0     |                0 |           0.113 |              1     |        40.571 |         nan     |
| ('15', 'rain', 'matsense')              |        0.988 |              0.303 |          0.009 |       14.127 |     0.506 |              0 |            0.023 |                0 |           0.113 |              0.737 |        40.817 |         nan     |
| ('15', 'rain', 'shuffled')              |        0.988 |              0.284 |          0.008 |       14.796 |     0.496 |              0 |            0.023 |                0 |           0.112 |              0.737 |        43.571 |         nan     |
| ('15', 'rain', 'uniform')               |        0.988 |              0.297 |          0.007 |       13.972 |     0.482 |              0 |            0.023 |                0 |           0.112 |              0.736 |        40.886 |         nan     |
| ('15', 'rain', 'unmodified')            |        0.988 |              0.302 |          0.007 |       14.164 |     0.554 |              0 |            0     |                0 |           0.113 |              1     |        39.7   |         nan     |
| ('15', 'rain', 'unmodified(repeat)')    |        0.988 |              0.306 |          0.007 |       14.821 |     0.579 |              0 |            0     |                0 |           0.113 |              1     |        40.541 |         nan     |
| ('16', 'nominal', 'matsense')           |        0.604 |              0.098 |          0.004 |        8.84  |     2.208 |              0 |            0     |                0 |           0.145 |              0.743 |        41.911 |           4.967 |
| ('16', 'nominal', 'shuffled')           |        0.605 |              0.092 |          0.004 |        8.572 |     2.221 |              0 |            0     |                0 |           0.145 |              0.744 |        43.379 |           4.846 |
| ('16', 'nominal', 'uniform')            |        0.604 |              0.074 |          0.003 |        8.726 |     2.219 |              0 |            0     |                0 |           0.146 |              0.744 |        41.895 |           4.866 |
| ('16', 'nominal', 'unmodified')         |        0.604 |              0.073 |          0.003 |        8.397 |     2.254 |              0 |            0     |                0 |           0.144 |              1     |        40.822 |           4.972 |
| ('16', 'nominal', 'unmodified(repeat)') |        0.603 |              0.071 |          0.003 |        8.112 |     2.246 |              0 |            0     |                0 |           0.144 |              1     |        40.849 |           5.041 |
| ('16', 'rain', 'matsense')              |        0.605 |              0.107 |          0.004 |        9.265 |     1.97  |              0 |            0.022 |                0 |           0.145 |              0.724 |        41.582 |           4.752 |
| ('16', 'rain', 'shuffled')              |        0.605 |              0.103 |          0.004 |        8.752 |     2.218 |              0 |            0.022 |                0 |           0.145 |              0.724 |        43.577 |           4.843 |
| ('16', 'rain', 'uniform')               |        0.604 |              0.078 |          0.003 |        8.581 |     2.2   |              0 |            0.022 |                0 |           0.146 |              0.724 |        42.033 |           4.889 |
| ('16', 'rain', 'unmodified')            |        0.605 |              0.071 |          0.003 |        8.621 |     2.274 |              0 |            0     |                0 |           0.144 |              1     |        41.316 |           4.775 |
| ('16', 'rain', 'unmodified(repeat)')    |        0.604 |              0.07  |          0.003 |        8.406 |     2.221 |              0 |            0     |                0 |           0.144 |              1     |        41.206 |           4.97  |
| ('18', 'nominal', 'matsense')           |        0.429 |              0.303 |          0.01  |       17.125 |     0.542 |              0 |            0     |                0 |           0.123 |              0.716 |        38.255 |           1.235 |
| ('18', 'nominal', 'shuffled')           |        0.425 |              0.327 |          0.009 |       17.736 |     0.592 |              0 |            0     |                0 |           0.124 |              0.717 |        39.872 |           1.675 |
| ('18', 'nominal', 'uniform')            |        0.423 |              0.321 |          0.007 |       18.105 |     0.613 |              0 |            0     |                0 |           0.124 |              0.718 |        38.713 |           1.931 |
| ('18', 'nominal', 'unmodified')         |        0.432 |              0.253 |          0.008 |       17.212 |     0.542 |              0 |            0     |                0 |           0.119 |              1     |        37.819 |           0.908 |
| ('18', 'nominal', 'unmodified(repeat)') |        0.431 |              0.25  |          0.007 |       17.471 |     0.558 |              0 |            0     |                0 |           0.119 |              1     |        39.377 |           1.027 |
| ('18', 'rain', 'matsense')              |        0.43  |              0.307 |          0.011 |       17.659 |     0.529 |              0 |            0.028 |                0 |           0.124 |              0.689 |        38.677 |           1.124 |
| ('18', 'rain', 'shuffled')              |        0.426 |              0.329 |          0.011 |       17.501 |     0.569 |              0 |            0.028 |                0 |           0.124 |              0.69  |        40.028 |           1.553 |
| ('18', 'rain', 'uniform')               |        0.424 |              0.318 |          0.008 |       17.924 |     0.588 |              0 |            0.028 |                0 |           0.124 |              0.691 |        39.658 |           1.744 |
| ('18', 'rain', 'unmodified')            |        0.433 |              0.252 |          0.008 |       17.579 |     0.52  |              0 |            0     |                0 |           0.118 |              1     |        36.834 |           0.729 |
| ('18', 'rain', 'unmodified(repeat)')    |        0.427 |              0.252 |          0.007 |       17.4   |     0.597 |              0 |            0     |                0 |           0.12  |              1     |        36.83  |           1.498 |
