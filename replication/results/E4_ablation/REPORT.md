# Campaign matsense_ablation_2026-10

Completed runs: 150 of 150. Agent: lav_lav. Profile: e3f9708d9949. Code: 1965ab803c39.

## Frechet distance to the block's unmodified run (m)

`noise` is the second unmodified run of the block: the reference every effect has to exceed.

|                                  |   count |   25% |   50% |   75% |
|:---------------------------------|--------:|------:|------:|------:|
| ('05', 'rain', 'geometry_only')  |      10 | 0.511 | 0.558 | 0.668 |
| ('05', 'rain', 'intensity_only') |      10 | 2.476 | 2.594 | 2.637 |
| ('05', 'rain', 'matsense')       |      10 | 2.448 | 2.557 | 2.644 |
| ('05', 'rain', 'noise')          |      10 | 0.456 | 0.577 | 0.632 |
| ('09', 'rain', 'geometry_only')  |      10 | 0.504 | 0.563 | 0.614 |
| ('09', 'rain', 'intensity_only') |      10 | 0.683 | 0.715 | 0.781 |
| ('09', 'rain', 'matsense')       |      10 | 0.726 | 0.766 | 0.798 |
| ('09', 'rain', 'noise')          |      10 | 0.537 | 0.596 | 0.65  |
| ('15', 'rain', 'geometry_only')  |      10 | 0.619 | 0.627 | 0.761 |
| ('15', 'rain', 'intensity_only') |      10 | 0.639 | 0.669 | 0.72  |
| ('15', 'rain', 'matsense')       |      10 | 0.666 | 0.695 | 0.919 |
| ('15', 'rain', 'noise')          |      10 | 0.645 | 0.756 | 0.941 |

## Paired tests (Wilcoxon, Holm over all rows)

`min_attainable_p` is the smallest p a Wilcoxon test can give with that many pairs: if it is above 0.05 the cell cannot reach significance by design.

|   scenario_id | condition   | a        | b     |   n_pairs |   median_a |   median_b |   median_diff |      p |   min_attainable_p |   p_holm | significant   |
|--------------:|:------------|:---------|:------|----------:|-----------:|-----------:|--------------:|-------:|-------------------:|---------:|:--------------|
|            05 | rain        | matsense | noise |        10 |     2.5569 |     0.5773 |        1.8879 | 0.002  |              0.002 |   0.0059 | True          |
|            09 | rain        | matsense | noise |        10 |     0.7659 |     0.5956 |        0.126  | 0.002  |              0.002 |   0.0059 | True          |
|            15 | rain        | matsense | noise |        10 |     0.6945 |     0.7562 |       -0.0072 | 0.9219 |              0.002 |   0.9219 | False         |

## Termination counts

|                                      |   max_time |   route_completed |
|:-------------------------------------|-----------:|------------------:|
| ('05', 'rain', 'geometry_only')      |          0 |                10 |
| ('05', 'rain', 'intensity_only')     |          0 |                10 |
| ('05', 'rain', 'matsense')           |          0 |                10 |
| ('05', 'rain', 'unmodified')         |          0 |                10 |
| ('05', 'rain', 'unmodified(repeat)') |          0 |                10 |
| ('09', 'rain', 'geometry_only')      |          0 |                10 |
| ('09', 'rain', 'intensity_only')     |          0 |                10 |
| ('09', 'rain', 'matsense')           |          0 |                10 |
| ('09', 'rain', 'unmodified')         |          0 |                10 |
| ('09', 'rain', 'unmodified(repeat)') |          0 |                10 |
| ('15', 'rain', 'geometry_only')      |          0 |                10 |
| ('15', 'rain', 'intensity_only')     |          0 |                10 |
| ('15', 'rain', 'matsense')           |          0 |                10 |
| ('15', 'rain', 'unmodified')         |          1 |                 9 |
| ('15', 'rain', 'unmodified(repeat)') |          0 |                10 |

## Medians of the run metrics

|                                      |   completion |   cross_track_mean |   steer_jitter |   peak_decel |   min_ttc |   n_collisions |   drop_frac_mean |   unmatched_frac |   unmapped_frac |   level_ratio_mean |   hook_ms_p95 |
|:-------------------------------------|-------------:|-------------------:|---------------:|-------------:|----------:|---------------:|-----------------:|-----------------:|----------------:|-------------------:|--------------:|
| ('05', 'rain', 'geometry_only')      |        0.987 |              0.34  |          0.005 |        7.415 |     1.784 |              0 |            0.032 |                0 |           0.034 |              1     |        38.636 |
| ('05', 'rain', 'intensity_only')     |        0.987 |              1.957 |          0.012 |        4.742 |     3.508 |              0 |            0     |                0 |           0.035 |              0.651 |        38.363 |
| ('05', 'rain', 'matsense')           |        0.987 |              1.956 |          0.012 |        5.008 |     3.005 |              0 |            0.032 |                0 |           0.035 |              0.654 |        40.555 |
| ('05', 'rain', 'unmodified')         |        0.988 |              0.345 |          0.004 |        8.989 |     1.856 |              0 |            0     |                0 |           0.034 |              1     |        37.602 |
| ('05', 'rain', 'unmodified(repeat)') |        0.987 |              0.345 |          0.004 |        4.465 |     1.751 |              0 |            0     |                0 |           0.034 |              1     |        38.002 |
| ('09', 'rain', 'geometry_only')      |        0.986 |              0.191 |          0.004 |       17.829 |     0.405 |              0 |            0.028 |                0 |           0.12  |              1     |        39.836 |
| ('09', 'rain', 'intensity_only')     |        0.986 |              0.295 |          0.005 |       17.882 |     0.408 |              0 |            0     |                0 |           0.122 |              0.687 |        39.375 |
| ('09', 'rain', 'matsense')           |        0.986 |              0.298 |          0.005 |       17.824 |     0.407 |              0 |            0.028 |                0 |           0.122 |              0.691 |        39.215 |
| ('09', 'rain', 'unmodified')         |        0.986 |              0.193 |          0.004 |       17.75  |     0.398 |              0 |            0     |                0 |           0.12  |              1     |        37.888 |
| ('09', 'rain', 'unmodified(repeat)') |        0.986 |              0.19  |          0.004 |       17.752 |     0.397 |              0 |            0     |                0 |           0.12  |              1     |        35.785 |
| ('15', 'rain', 'geometry_only')      |        0.988 |              0.306 |          0.007 |       14.914 |     0.558 |              0 |            0.023 |                0 |           0.112 |              1     |        41.724 |
| ('15', 'rain', 'intensity_only')     |        0.988 |              0.281 |          0.009 |       14.409 |     0.498 |              0 |            0     |                0 |           0.114 |              0.734 |        41.033 |
| ('15', 'rain', 'matsense')           |        0.988 |              0.279 |          0.008 |       14.056 |     0.488 |              0 |            0.023 |                0 |           0.114 |              0.737 |        41.778 |
| ('15', 'rain', 'unmodified')         |        0.988 |              0.318 |          0.006 |       14.239 |     0.415 |              0 |            0     |                0 |           0.111 |              1     |        40.151 |
| ('15', 'rain', 'unmodified(repeat)') |        0.988 |              0.311 |          0.007 |       14.129 |     0.57  |              0 |            0     |                0 |           0.112 |              1     |        39.945 |
