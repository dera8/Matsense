# Operator ablation

Pairs available: 120. Holm over the 12 tests below (family declared in experiments/ablation/README.md).

## Frechet distance to the block's unmodified run (m)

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

## Paired tests

|   scenario_id | condition   | a              | b        |   n_pairs |   median_a |   median_b |   median_diff |   a_below_b |      p |   min_attainable_p |   p_holm | significant   |
|--------------:|:------------|:---------------|:---------|----------:|-----------:|-----------:|--------------:|------------:|-------:|-------------------:|---------:|:--------------|
|            05 | rain        | intensity_only | noise    |        10 |     2.5941 |     0.5773 |        1.9636 |           0 | 0.002  |              0.002 |   0.0234 | True          |
|            05 | rain        | geometry_only  | noise    |        10 |     0.5578 |     0.5773 |        0.043  |           4 | 0.7695 |              0.002 |   1      | False         |
|            05 | rain        | intensity_only | matsense |        10 |     2.5941 |     2.5569 |       -0.0281 |           6 | 1      |              0.002 |   1      | False         |
|            05 | rain        | geometry_only  | matsense |        10 |     0.5578 |     2.5569 |       -1.8924 |          10 | 0.002  |              0.002 |   0.0234 | True          |
|            09 | rain        | intensity_only | noise    |        10 |     0.7147 |     0.5956 |        0.1517 |           0 | 0.002  |              0.002 |   0.0234 | True          |
|            09 | rain        | geometry_only  | noise    |        10 |     0.5634 |     0.5956 |       -0.0418 |           8 | 0.375  |              0.002 |   1      | False         |
|            09 | rain        | intensity_only | matsense |        10 |     0.7147 |     0.7659 |       -0.0134 |           7 | 0.1602 |              0.002 |   0.9609 | False         |
|            09 | rain        | geometry_only  | matsense |        10 |     0.5634 |     0.7659 |       -0.1848 |          10 | 0.002  |              0.002 |   0.0234 | True          |
|            15 | rain        | intensity_only | noise    |        10 |     0.6692 |     0.7562 |        0.0292 |           4 | 0.8457 |              0.002 |   1      | False         |
|            15 | rain        | geometry_only  | noise    |        10 |     0.6271 |     0.7562 |       -0.0625 |           8 | 0.1055 |              0.002 |   0.7383 | False         |
|            15 | rain        | intensity_only | matsense |        10 |     0.6692 |     0.6945 |       -0.0203 |           6 | 0.375  |              0.002 |   1      | False         |
|            15 | rain        | geometry_only  | matsense |        10 |     0.6271 |     0.6945 |       -0.1274 |           8 | 0.0273 |              0.002 |   0.2188 | False         |
