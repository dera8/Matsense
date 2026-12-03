# Campaign matsense_tfpp_2026-11

Completed runs: 500 of 500. Agent: tfv4_l6_0. Profile: e3f9708d9949. Code: 1965ab803c39.

## Frechet distance to the block's unmodified run (m)

`noise` is the second unmodified run of the block: the reference every effect has to exceed.

|                               |   count |   25% |   50% |   75% |
|:------------------------------|--------:|------:|------:|------:|
| ('05', 'nominal', 'matsense') |      10 | 0.51  | 0.703 | 0.932 |
| ('05', 'nominal', 'noise')    |      10 | 0.446 | 0.791 | 1.003 |
| ('05', 'nominal', 'shuffled') |      10 | 0.254 | 0.649 | 0.792 |
| ('05', 'nominal', 'uniform')  |      10 | 0.457 | 0.641 | 0.929 |
| ('05', 'rain', 'matsense')    |      10 | 0.465 | 0.781 | 1.06  |
| ('05', 'rain', 'noise')       |      10 | 0.468 | 0.473 | 0.899 |
| ('05', 'rain', 'shuffled')    |      10 | 0.222 | 0.419 | 0.609 |
| ('05', 'rain', 'uniform')     |      10 | 0.486 | 0.632 | 0.901 |
| ('09', 'nominal', 'matsense') |      10 | 0.525 | 0.569 | 0.591 |
| ('09', 'nominal', 'noise')    |      10 | 0.537 | 0.578 | 0.598 |
| ('09', 'nominal', 'shuffled') |      10 | 0.54  | 0.578 | 0.593 |
| ('09', 'nominal', 'uniform')  |      10 | 0.546 | 0.567 | 0.599 |
| ('09', 'rain', 'matsense')    |      10 | 0.506 | 0.548 | 0.586 |
| ('09', 'rain', 'noise')       |      10 | 0.564 | 0.591 | 0.612 |
| ('09', 'rain', 'shuffled')    |      10 | 0.521 | 0.557 | 0.577 |
| ('09', 'rain', 'uniform')     |      10 | 0.521 | 0.571 | 0.586 |
| ('15', 'nominal', 'matsense') |      10 | 0.456 | 0.56  | 0.575 |
| ('15', 'nominal', 'noise')    |      10 | 0.438 | 0.515 | 0.595 |
| ('15', 'nominal', 'shuffled') |      10 | 0.342 | 0.399 | 0.556 |
| ('15', 'nominal', 'uniform')  |      10 | 0.396 | 0.605 | 0.615 |
| ('15', 'rain', 'matsense')    |      10 | 0.38  | 0.462 | 0.6   |
| ('15', 'rain', 'noise')       |      10 | 0.398 | 0.518 | 0.614 |
| ('15', 'rain', 'shuffled')    |      10 | 0.524 | 0.553 | 0.594 |
| ('15', 'rain', 'uniform')     |      10 | 0.292 | 0.397 | 0.605 |
| ('16', 'nominal', 'matsense') |      10 | 0.285 | 0.492 | 0.619 |
| ('16', 'nominal', 'noise')    |      10 | 0.352 | 0.513 | 0.809 |
| ('16', 'nominal', 'shuffled') |      10 | 0.435 | 0.65  | 0.776 |
| ('16', 'nominal', 'uniform')  |      10 | 0.411 | 0.572 | 0.848 |
| ('16', 'rain', 'matsense')    |      10 | 0.421 | 0.521 | 0.577 |
| ('16', 'rain', 'noise')       |      10 | 0.353 | 0.425 | 0.593 |
| ('16', 'rain', 'shuffled')    |      10 | 0.524 | 0.567 | 0.644 |
| ('16', 'rain', 'uniform')     |      10 | 0.533 | 0.62  | 0.754 |
| ('18', 'nominal', 'matsense') |      10 | 0.261 | 0.386 | 0.471 |
| ('18', 'nominal', 'noise')    |      10 | 0.3   | 0.438 | 0.691 |
| ('18', 'nominal', 'shuffled') |      10 | 0.198 | 0.404 | 0.592 |
| ('18', 'nominal', 'uniform')  |      10 | 0.335 | 0.434 | 0.625 |
| ('18', 'rain', 'matsense')    |      10 | 0.184 | 0.232 | 0.351 |
| ('18', 'rain', 'noise')       |      10 | 0.148 | 0.183 | 0.599 |
| ('18', 'rain', 'shuffled')    |      10 | 0.228 | 0.386 | 0.583 |
| ('18', 'rain', 'uniform')     |      10 | 0.184 | 0.458 | 0.602 |

## Paired tests (Wilcoxon, Holm over all rows)

`min_attainable_p` is the smallest p a Wilcoxon test can give with that many pairs: if it is above 0.05 the cell cannot reach significance by design.

|   scenario_id | condition   | a        | b        |   n_pairs |   median_a |   median_b |   median_diff |      p |   min_attainable_p |   p_holm | significant   |
|--------------:|:------------|:---------|:---------|----------:|-----------:|-----------:|--------------:|-------:|-------------------:|---------:|:--------------|
|            05 | nominal     | matsense | uniform  |        10 |     0.7031 |     0.6407 |        0.0446 | 0.5566 |              0.002 |        1 | False         |
|            05 | nominal     | matsense | shuffled |        10 |     0.7031 |     0.6494 |        0.1395 | 0.2754 |              0.002 |        1 | False         |
|            05 | nominal     | matsense | noise    |        10 |     0.7031 |     0.7909 |       -0.1583 | 0.7695 |              0.002 |        1 | False         |
|            05 | nominal     | uniform  | noise    |        10 |     0.6407 |     0.7909 |       -0.0459 | 0.7695 |              0.002 |        1 | False         |
|            05 | nominal     | shuffled | noise    |        10 |     0.6494 |     0.7909 |       -0.0162 | 0.5566 |              0.002 |        1 | False         |
|            05 | rain        | matsense | uniform  |        10 |     0.7815 |     0.6316 |       -0.0182 | 1      |              0.002 |        1 | False         |
|            05 | rain        | matsense | shuffled |        10 |     0.7815 |     0.4187 |       -0.0069 | 0.5566 |              0.002 |        1 | False         |
|            05 | rain        | matsense | noise    |        10 |     0.7815 |     0.4725 |        0.0086 | 0.5566 |              0.002 |        1 | False         |
|            05 | rain        | uniform  | noise    |        10 |     0.6316 |     0.4725 |        0.0425 | 0.6953 |              0.002 |        1 | False         |
|            05 | rain        | shuffled | noise    |        10 |     0.4187 |     0.4725 |       -0.0183 | 0.5566 |              0.002 |        1 | False         |
|            09 | nominal     | matsense | uniform  |        10 |     0.5686 |     0.567  |       -0.0185 | 0.7695 |              0.002 |        1 | False         |
|            09 | nominal     | matsense | shuffled |        10 |     0.5686 |     0.5781 |       -0.0126 | 0.625  |              0.002 |        1 | False         |
|            09 | nominal     | matsense | noise    |        10 |     0.5686 |     0.5778 |       -0.0265 | 0.8457 |              0.002 |        1 | False         |
|            09 | nominal     | uniform  | noise    |        10 |     0.567  |     0.5778 |       -0.008  | 0.8457 |              0.002 |        1 | False         |
|            09 | nominal     | shuffled | noise    |        10 |     0.5781 |     0.5778 |       -0.0068 | 0.9219 |              0.002 |        1 | False         |
|            09 | rain        | matsense | uniform  |        10 |     0.5477 |     0.571  |       -0.0002 | 0.6953 |              0.002 |        1 | False         |
|            09 | rain        | matsense | shuffled |        10 |     0.5477 |     0.5565 |       -0.0201 | 0.7695 |              0.002 |        1 | False         |
|            09 | rain        | matsense | noise    |        10 |     0.5477 |     0.5912 |       -0.0365 | 0.1934 |              0.002 |        1 | False         |
|            09 | rain        | uniform  | noise    |        10 |     0.571  |     0.5912 |       -0.0496 | 0.1309 |              0.002 |        1 | False         |
|            09 | rain        | shuffled | noise    |        10 |     0.5565 |     0.5912 |       -0.031  | 0.0273 |              0.002 |        1 | False         |
|            15 | nominal     | matsense | uniform  |        10 |     0.56   |     0.605  |       -0.0114 | 0.9219 |              0.002 |        1 | False         |
|            15 | nominal     | matsense | shuffled |        10 |     0.56   |     0.3985 |        0.0815 | 0.1309 |              0.002 |        1 | False         |
|            15 | nominal     | matsense | noise    |        10 |     0.56   |     0.5145 |        0.0056 | 0.9219 |              0.002 |        1 | False         |
|            15 | nominal     | uniform  | noise    |        10 |     0.605  |     0.5145 |       -0.0095 | 0.9219 |              0.002 |        1 | False         |
|            15 | nominal     | shuffled | noise    |        10 |     0.3985 |     0.5145 |       -0.0414 | 0.1055 |              0.002 |        1 | False         |
|            15 | rain        | matsense | uniform  |        10 |     0.4621 |     0.3966 |        0.0072 | 0.6953 |              0.002 |        1 | False         |
|            15 | rain        | matsense | shuffled |        10 |     0.4621 |     0.5525 |       -0.0871 | 0.1602 |              0.002 |        1 | False         |
|            15 | rain        | matsense | noise    |        10 |     0.4621 |     0.518  |       -0.0075 | 0.7695 |              0.002 |        1 | False         |
|            15 | rain        | uniform  | noise    |        10 |     0.3966 |     0.518  |       -0.0398 | 0.375  |              0.002 |        1 | False         |
|            15 | rain        | shuffled | noise    |        10 |     0.5525 |     0.518  |        0.0558 | 0.1934 |              0.002 |        1 | False         |
|            16 | nominal     | matsense | uniform  |        10 |     0.4921 |     0.5715 |       -0.0468 | 0.2754 |              0.002 |        1 | False         |
|            16 | nominal     | matsense | shuffled |        10 |     0.4921 |     0.65   |       -0.1375 | 0.375  |              0.002 |        1 | False         |
|            16 | nominal     | matsense | noise    |        10 |     0.4921 |     0.5132 |       -0.0715 | 0.375  |              0.002 |        1 | False         |
|            16 | nominal     | uniform  | noise    |        10 |     0.5715 |     0.5132 |        0.0101 | 0.3223 |              0.002 |        1 | False         |
|            16 | nominal     | shuffled | noise    |        10 |     0.65   |     0.5132 |        0.0479 | 0.625  |              0.002 |        1 | False         |
|            16 | rain        | matsense | uniform  |        10 |     0.5205 |     0.6202 |       -0.125  | 0.1602 |              0.002 |        1 | False         |
|            16 | rain        | matsense | shuffled |        10 |     0.5205 |     0.567  |       -0.0395 | 0.5566 |              0.002 |        1 | False         |
|            16 | rain        | matsense | noise    |        10 |     0.5205 |     0.425  |        0.0676 | 0.1602 |              0.002 |        1 | False         |
|            16 | rain        | uniform  | noise    |        10 |     0.6202 |     0.425  |        0.205  | 0.1055 |              0.002 |        1 | False         |
|            16 | rain        | shuffled | noise    |        10 |     0.567  |     0.425  |        0.1296 | 0.2324 |              0.002 |        1 | False         |
|            18 | nominal     | matsense | uniform  |        10 |     0.3861 |     0.4339 |       -0.0209 | 0.3223 |              0.002 |        1 | False         |
|            18 | nominal     | matsense | shuffled |        10 |     0.3861 |     0.404  |       -0.0409 | 0.5566 |              0.002 |        1 | False         |
|            18 | nominal     | matsense | noise    |        10 |     0.3861 |     0.4383 |       -0.1022 | 0.3223 |              0.002 |        1 | False         |
|            18 | nominal     | uniform  | noise    |        10 |     0.4339 |     0.4383 |       -0.051  | 0.625  |              0.002 |        1 | False         |
|            18 | nominal     | shuffled | noise    |        10 |     0.404  |     0.4383 |       -0.063  | 0.3223 |              0.002 |        1 | False         |
|            18 | rain        | matsense | uniform  |        10 |     0.232  |     0.4576 |        0.009  | 0.5566 |              0.002 |        1 | False         |
|            18 | rain        | matsense | shuffled |        10 |     0.232  |     0.3862 |       -0.0135 | 0.375  |              0.002 |        1 | False         |
|            18 | rain        | matsense | noise    |        10 |     0.232  |     0.1825 |        0.032  | 1      |              0.002 |        1 | False         |
|            18 | rain        | uniform  | noise    |        10 |     0.4576 |     0.1825 |       -0.004  | 1      |              0.002 |        1 | False         |
|            18 | rain        | shuffled | noise    |        10 |     0.3862 |     0.1825 |        0.0496 | 0.6953 |              0.002 |        1 | False         |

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
| ('15', 'nominal', 'matsense')           |                10 |            0 |
| ('15', 'nominal', 'shuffled')           |                10 |            0 |
| ('15', 'nominal', 'uniform')            |                10 |            0 |
| ('15', 'nominal', 'unmodified')         |                10 |            0 |
| ('15', 'nominal', 'unmodified(repeat)') |                10 |            0 |
| ('15', 'rain', 'matsense')              |                10 |            0 |
| ('15', 'rain', 'shuffled')              |                10 |            0 |
| ('15', 'rain', 'uniform')               |                10 |            0 |
| ('15', 'rain', 'unmodified')            |                10 |            0 |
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
| ('05', 'nominal', 'matsense')           |        0.986 |              0.022 |          0.001 |       12.725 |     5.57  |              0 |            0     |                0 |           0.036 |              0.679 |        40.708 |         nan     |
| ('05', 'nominal', 'shuffled')           |        0.987 |              0.024 |          0.001 |       12.731 |     5.558 |              0 |            0     |                0 |           0.036 |              0.679 |        41.899 |         nan     |
| ('05', 'nominal', 'uniform')            |        0.986 |              0.023 |          0.001 |       12.725 |     5.566 |              0 |            0     |                0 |           0.036 |              0.679 |        40.303 |         nan     |
| ('05', 'nominal', 'unmodified')         |        0.987 |              0.022 |          0.001 |       12.725 |     5.565 |              0 |            0     |                0 |           0.035 |              1     |        39.989 |         nan     |
| ('05', 'nominal', 'unmodified(repeat)') |        0.987 |              0.027 |          0.001 |       12.734 |     5.6   |              0 |            0     |                0 |           0.035 |              1     |        40.614 |         nan     |
| ('05', 'rain', 'matsense')              |        0.987 |              0.023 |          0.001 |       12.726 |     5.57  |              0 |            0.032 |                0 |           0.036 |              0.648 |        40.532 |         nan     |
| ('05', 'rain', 'shuffled')              |        0.987 |              0.022 |          0.001 |       12.729 |     5.574 |              0 |            0.032 |                0 |           0.036 |              0.648 |        40.659 |         nan     |
| ('05', 'rain', 'uniform')               |        0.986 |              0.025 |          0.001 |       12.729 |     5.582 |              0 |            0.032 |                0 |           0.035 |              0.648 |        40.662 |         nan     |
| ('05', 'rain', 'unmodified')            |        0.987 |              0.022 |          0.001 |       12.734 |     5.572 |              0 |            0     |                0 |           0.036 |              1     |        39.277 |         nan     |
| ('05', 'rain', 'unmodified(repeat)')    |        0.987 |              0.023 |          0.001 |       12.735 |     5.57  |              0 |            0     |                0 |           0.036 |              1     |        38.254 |         nan     |
| ('09', 'nominal', 'matsense')           |        0.986 |              0.095 |          0.001 |       13.052 |     0.56  |              0 |            0     |                0 |           0.123 |              0.72  |        38.935 |         nan     |
| ('09', 'nominal', 'shuffled')           |        0.986 |              0.094 |          0.001 |       12.997 |     0.583 |              0 |            0     |                0 |           0.123 |              0.72  |        38.842 |         nan     |
| ('09', 'nominal', 'uniform')            |        0.986 |              0.095 |          0.001 |       13.304 |     0.582 |              0 |            0     |                0 |           0.123 |              0.72  |        38.368 |         nan     |
| ('09', 'nominal', 'unmodified')         |        0.986 |              0.095 |          0.001 |       13.97  |     0.582 |              0 |            0     |                0 |           0.123 |              1     |        36.601 |         nan     |
| ('09', 'nominal', 'unmodified(repeat)') |        0.986 |              0.095 |          0.001 |       13.349 |     0.556 |              0 |            0     |                0 |           0.123 |              1     |        35.216 |         nan     |
| ('09', 'rain', 'matsense')              |        0.987 |              0.095 |          0.001 |       13.021 |     0.578 |              0 |            0.028 |                0 |           0.123 |              0.694 |        38.311 |         nan     |
| ('09', 'rain', 'shuffled')              |        0.986 |              0.095 |          0.001 |       12.887 |     0.582 |              0 |            0.028 |                0 |           0.123 |              0.694 |        39.313 |         nan     |
| ('09', 'rain', 'uniform')               |        0.986 |              0.094 |          0.001 |       13.254 |     0.581 |              0 |            0.028 |                0 |           0.123 |              0.694 |        37.732 |         nan     |
| ('09', 'rain', 'unmodified')            |        0.986 |              0.096 |          0.001 |       12.742 |     0.569 |              0 |            0     |                0 |           0.123 |              1     |        36.415 |         nan     |
| ('09', 'rain', 'unmodified(repeat)')    |        0.986 |              0.093 |          0.001 |       12.985 |     0.571 |              0 |            0     |                0 |           0.123 |              1     |        37.435 |         nan     |
| ('15', 'nominal', 'matsense')           |        0.988 |              0.061 |          0.003 |        3.137 |     0.381 |              0 |            0     |                0 |           0.112 |              0.757 |        45.619 |         nan     |
| ('15', 'nominal', 'shuffled')           |        0.988 |              0.062 |          0.003 |        3.226 |     0.382 |              0 |            0     |                0 |           0.112 |              0.757 |        47.889 |         nan     |
| ('15', 'nominal', 'uniform')            |        0.988 |              0.062 |          0.003 |        3.244 |     0.382 |              0 |            0     |                0 |           0.112 |              0.757 |        47.222 |         nan     |
| ('15', 'nominal', 'unmodified')         |        0.988 |              0.062 |          0.003 |        3.205 |     0.379 |              0 |            0     |                0 |           0.112 |              1     |        44.467 |         nan     |
| ('15', 'nominal', 'unmodified(repeat)') |        0.988 |              0.062 |          0.003 |        3.245 |     0.386 |              0 |            0     |                0 |           0.112 |              1     |        43.168 |         nan     |
| ('15', 'rain', 'matsense')              |        0.988 |              0.062 |          0.003 |        3.257 |     0.383 |              0 |            0.022 |                0 |           0.112 |              0.737 |        45.677 |         nan     |
| ('15', 'rain', 'shuffled')              |        0.989 |              0.062 |          0.003 |        3.337 |     0.386 |              0 |            0.022 |                0 |           0.112 |              0.738 |        47.211 |         nan     |
| ('15', 'rain', 'uniform')               |        0.989 |              0.061 |          0.003 |        3.237 |     0.38  |              0 |            0.023 |                0 |           0.112 |              0.738 |        44.812 |         nan     |
| ('15', 'rain', 'unmodified')            |        0.989 |              0.062 |          0.003 |        3.225 |     0.382 |              0 |            0     |                0 |           0.112 |              1     |        44.426 |         nan     |
| ('15', 'rain', 'unmodified(repeat)')    |        0.988 |              0.06  |          0.003 |        3.195 |     0.383 |              0 |            0     |                0 |           0.112 |              1     |        44.362 |         nan     |
| ('16', 'nominal', 'matsense')           |        0.62  |              0.038 |          0.001 |       11.604 |     1.592 |              0 |            0     |                0 |           0.151 |              0.748 |        45.91  |           2.731 |
| ('16', 'nominal', 'shuffled')           |        0.621 |              0.037 |          0.001 |       11.617 |     1.598 |              0 |            0     |                0 |           0.151 |              0.748 |        47.138 |           2.49  |
| ('16', 'nominal', 'uniform')            |        0.621 |              0.038 |          0.001 |       11.593 |     1.576 |              0 |            0     |                0 |           0.152 |              0.748 |        46.729 |           2.593 |
| ('16', 'nominal', 'unmodified')         |        0.62  |              0.038 |          0.001 |       11.692 |     1.605 |              0 |            0     |                0 |           0.151 |              1     |        45.083 |           2.633 |
| ('16', 'nominal', 'unmodified(repeat)') |        0.62  |              0.038 |          0.001 |       11.406 |     1.584 |              0 |            0     |                0 |           0.151 |              1     |        44.552 |           2.696 |
| ('16', 'rain', 'matsense')              |        0.619 |              0.038 |          0.001 |       12.477 |     1.591 |              0 |            0.022 |                0 |           0.151 |              0.729 |        46.355 |           2.785 |
| ('16', 'rain', 'shuffled')              |        0.621 |              0.038 |          0.001 |       11.383 |     1.614 |              0 |            0.022 |                0 |           0.152 |              0.729 |        48.737 |           2.53  |
| ('16', 'rain', 'uniform')               |        0.623 |              0.037 |          0.001 |       10.162 |     1.61  |              0 |            0.022 |                0 |           0.152 |              0.73  |        46.149 |           2.288 |
| ('16', 'rain', 'unmodified')            |        0.621 |              0.038 |          0.001 |       11.812 |     1.482 |              0 |            0     |                0 |           0.152 |              1     |        43.64  |           2.548 |
| ('16', 'rain', 'unmodified(repeat)')    |        0.621 |              0.038 |          0.001 |       12.113 |     1.58  |              0 |            0     |                0 |           0.151 |              1     |        43.512 |           2.615 |
| ('18', 'nominal', 'matsense')           |        0.436 |              0.054 |          0.001 |       13.07  |     0.601 |              0 |            0     |                0 |           0.125 |              0.719 |        37.515 |           0.347 |
| ('18', 'nominal', 'shuffled')           |        0.437 |              0.054 |          0.001 |       12.991 |     0.62  |              0 |            0     |                0 |           0.125 |              0.719 |        39.833 |           0.249 |
| ('18', 'nominal', 'uniform')            |        0.434 |              0.054 |          0.001 |       13.3   |     0.592 |              0 |            0     |                0 |           0.125 |              0.719 |        38.365 |           0.554 |
| ('18', 'nominal', 'unmodified')         |        0.437 |              0.055 |          0.001 |       13.284 |     0.601 |              0 |            0     |                0 |           0.125 |              1     |        36.355 |           0.235 |
| ('18', 'nominal', 'unmodified(repeat)') |        0.432 |              0.053 |          0.001 |       13.026 |     0.622 |              0 |            0     |                0 |           0.125 |              1     |        37.187 |           0.846 |
| ('18', 'rain', 'matsense')              |        0.437 |              0.055 |          0.001 |       13.387 |     0.57  |              0 |            0.028 |                0 |           0.125 |              0.693 |        37.948 |           0.237 |
| ('18', 'rain', 'shuffled')              |        0.436 |              0.054 |          0.001 |       12.94  |     0.608 |              0 |            0.028 |                0 |           0.125 |              0.693 |        38.645 |           0.326 |
| ('18', 'rain', 'uniform')               |        0.437 |              0.054 |          0.001 |       13.242 |     0.603 |              0 |            0.028 |                0 |           0.125 |              0.693 |        38.518 |           0.286 |
| ('18', 'rain', 'unmodified')            |        0.437 |              0.054 |          0.001 |       12.804 |     0.619 |              0 |            0     |                0 |           0.125 |              1     |        36.251 |           0.274 |
| ('18', 'rain', 'unmodified(repeat)')    |        0.437 |              0.054 |          0.001 |       13.2   |     0.593 |              0 |            0     |                0 |           0.125 |              1     |        36.164 |           0.251 |
