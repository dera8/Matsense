# Real vs simulated LiDAR on the reconstructed street (check B), pre-registered plan

Written on 2026-12-01, before any code or data of this check.

## Question

On Guerickestraße, the street the `fortiss` CARLA map reconstructs, does the simulated LiDAR intensity
agree better with the real VLP-32 intensity when MatSense is applied than with CARLA's native intensity
(RAW) or with the MatSense factors shuffled among points (SHUFFLED)? Same sensor pose, same geometry,
point by point.

This is a check against real measurements. It is still not a full proof of realism (limits below).

## Data

- Real: the fortiss bags in `C:\Users\debor\Desktop\carla\fortiss_bags\bags` (37 files, plus
  `2025-11-07-12-09-01.bag` at the top level, 38 in all), all on Guerickestraße, all dry, VLP-32
  at 5 Hz, `/odom` in UTM 32 (the pose), `tf_static` localization → imar → velodyne32.
- Excluded as presumed calibration recordings: `2025-11-07-11-34-46_fixed`, `2025-11-07-11-41-18`,
  `2025-11-07-11-59-04` (labelled "nominal"; the paper fits β on three nominal traversals of the
  calibration road). This is an inference: the list of the twelve recordings used by
  `tools/calibrate_mci.py` is not on this machine. The Drive has a separate "calibration bags" folder
  whose content was never listed; if its file names are obtained, the exclusion is checked against it
  before the analysis is read, and the result is reported with the list actually used.
- Test set: the other 35 bags.
- Simulated: CARLA 0.9.16, map `fortiss`, opened by hand by the user. No vehicles are spawned: parked
  cars, people and other changes between the real street and the mesh are removed by the range check
  below, not modelled.

## Procedure

1. **Scans.** Per bag, one scan every 2 m of travel (stationary scans skipped). Points 3 to 60 m from
   the sensor.
2. **Pose.** Sensor pose = `/odom` pose (matched on bag receive time, as in `analyze_bag.py`) composed
   with the static transform to velodyne32, converted to CARLA (x = E − 692903.85, y = −(N − 5339004.67),
   left-handed angles). Height: CARLA road height at (x, y) plus the sensor height above the asphalt
   measured in the same real scan (ground plane fit as in `analyze_bag.py`), because the mesh's absolute
   altitude is not tied to UTM altitude.
3. **Simulated scan.** At that pose, one ray-cast LiDAR and one semantic LiDAR, sync mode, one full turn
   per tick. Geometry: VLP-32 field of view (+15° to −25°), 128 channels and 0.1° azimuth step, so that
   each real beam has a simulated ray near it (the VLP-32C's elevation table is not uniform). CARLA
   dropoff and noise off, attenuation 0.004 as in phase 1.
4. **Point matching.** Each real return is matched to the simulated ray nearest in direction, within
   0.3°, and kept only if the two ranges agree within max(0.15 m, 1 % of range). This keeps returns from
   the same static surface and drops parked cars, people, vegetation that grew and the mesh's gaps.
5. **Modes.** The simulated intensities of the matched returns go through `phase1/modes.py` with the
   frozen profile `realbag_empirical_v4`, condition nominal, the class from the semantic LiDAR
   (`match_tags`, tolerance 0.4°), shuffle seed 0, 5 m bins: RAW, UNIFORM, MATSENSE, SHUFFLED.

## Gates (if one fails: stop and report, no tuning to make it pass)

- **G1, tags.** At least 70 % of the simulated returns between 3 and 60 m have a calibrated class
  (asphalt, sidewalk, building, vegetation, car). An imported mesh can carry no CARLA tags; then
  MatSense leaves the cloud as it is and the check has no object.
- **G2, alignment.** On the first three test bags, at least 40 % of the real returns between 3 and 60 m
  are matched, and the median range difference of the matched returns is at most 0.10 m.
- **G3, determinism.** Five scans of one bag simulated twice: identical, or the difference is measured
  and reported as in amendment 7 of the AEB plan.

## Measures

Real and simulated intensities are in different units (VLP-32 raw 0–255, CARLA 0–1), so the measures
are scale-free. Consequence, stated in advance: **UNIFORM is RAW times one number, so on every
scale-free measure it is identical to RAW.** Against real data this check cannot separate the level
from RAW; it tests the material structure only.

- **Primary.** Per bag, the Spearman correlation between real and simulated intensity over the matched
  returns with a calibrated class. Contrasts, MATSENSE − RAW and MATSENSE − SHUFFLED, per bag.
  Exact Wilcoxon signed-rank over the 35 bags, two-sided, Holm over the 2 tests.
- **Secondary.**
  - The same in the 20–60 m band the profile was estimated in.
  - Per class, the median real intensity relative to asphalt (20–60 m), next to the MatSense β ratios.
    This tests whether the calibration transfers to other recordings of the same street.
  - Per bag, the median absolute log error after one scale per bag and mode (median of the log ratio).
  - Results per recording day (06-11, 07-11, 2026), as a robustness view.

## Limits, stated before the data

- Same street as the calibration: the class levels are not independent of the profile, only the
  recordings are. A held-out street with a reconstruction would be the stronger test.
- The 35 bags overlap in space: they are repeated recordings of one street, not 35 places. The p
  values describe agreement across recordings, not across environments.
- Dry only: no rainy bag of this street is available, so α is not tested.
- The exclusion of the calibration bags rests on an inference (see Data).
- Agreement of intensity rank is necessary for realism, not sufficient: geometry, dropout and
  multi-echo behaviour are not tested.

## Files (planned)

- `phase3/twin_extract.py` (fortiss_bags `.venv`, no ROS): scans, poses, real points per bag.
- `phase3/twin_simulate.py` (PCLA env, map open): simulated scans at the real poses, matching, gates.
- `phase3/twin_analyze.py`: modes, measures, tests → `data/twin_check/results.md`.
- Data in `data/twin_check/` (gitignored). Scripts refuse to overwrite existing folders.

## Amendments (all before any simulated data)

1. **Scan timing.** The Velodyne header stamps are regular (0.2 s apart) but about 107 s ahead of `/odom`
   (0.2 s in the 2026 bags and in `2025-11-06-14-08-12_fixed`); the bag receive time jitters by about
   ±0.03 s. Scan time = header stamp − the per-bag median of (header stamp − receive time). Each point is
   moved to the end of its turn with the 92 Hz `/odom` (its `time` field runs from −0.2 to 0 s), so the
   vehicle's motion during the turn (up to 0.8 m) does not smear the cloud.
2. **Sensor height.** The asphalt peak is searched between −2.5 and −1.2 m in the sensor frame (otherwise
   a wall or a parked car can win the histogram), and the simulation uses the per-bag median of the
   per-scan heights (1.60–1.73 m), since the sensor is rigidly mounted.
3. **Robustness subset, at the user's request.** The 26 short scenario bags repeat mostly the same 100 m
   of the west end, so that stretch weighs more in the 35-bag test. The primary analysis stays on all 35
   bags; the same contrasts are also reported on the 9 bags that cover at least 200 m of the street
   (`2025-11-06-13-52-54`, `-14-01-09`, `-14-08-12_fixed`, `-15-08-16`, `2025-11-07-11-48-31`,
   `-17-02-37_fixed`, `2026-02-16-23-26-40`, `2026-03-03-16-22-10`, `-16-28-08`), where each part of the
   street weighs about the same. With 9 bags the smallest possible exact two-sided p is 0.0039.
4. **Registration of the bag poses to the mesh (after the G2 failure, approved by the user).** G2 failed
   on the first run (1.1 % of the real returns matched, G1 and G3 passed). Diagnosis on three scans: the
   `fortiss` 3D mesh is rotated by about 2° and shifted by about 4–5 m from the poses derived from
   `/odom` and the OpenDRIVE offset (the road network comes from OpenStreetMap in the UTM grid; the mesh
   was imported separately, and 2° is close to the grid convergence at Munich, about 1.9°). Fix: one rigid
   2-D transform (rotation about a fixed pivot plus a translation), the same for every bag, estimated by
   ICP on above-ground points only (geometry, never intensity) from scans of the three excluded "nominal"
   bags, which are not in the test set. It is applied to every sensor pose (position and heading). G2 is
   then evaluated again on the first three test bags with unchanged thresholds; if it fails, stop. The
   first run's outputs are archived in `data/twin_check/archive_unregistered/`, not deleted.

## Outcome (2026-12-02)

Stopped at G2, twice. Without registration: 1.1 % of the real returns matched. With the registration of
amendment 4 (−1.5° about (173.7, −60.0), shift (3.0, −3.5) m, estimated on the three excluded bags): 1.2 %.
G1 (0.76 calibrated) and G3 (identical) passed both times. Diagnosis on a scan in the well-registered
stretch: 94 % of the real returns have a simulated ray in the same direction, but the simulated range is
4.3 m longer in the median. The mesh lacks most of what the real sensor hits first (parked cars, hedges,
trees, poles, fences), has surfaces where the real street is open, and is flat (z = 0) where the real
street is not. A point-to-point comparison is therefore not executable on this reconstruction. A weaker
class-level variant (class from the registered mesh, CARLA's range model applied to the real range) was
proposed and not run, at the user's choice. Outputs: `data/twin_check/` (gitignored), first run in
`archive_unregistered/`.
