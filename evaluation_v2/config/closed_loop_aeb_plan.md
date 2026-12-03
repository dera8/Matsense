# Closed-loop plan: emergency braking on an intensity-reading detector (fixed 2026-12-01, before any run)

## Question
When the perception of a safety function reads LiDAR intensity, does replacing CARLA's intensity with
MatSense change which scenarios end in a collision, beyond what the two level-matched, material-blind
controls change? Both directions count as a testing result:
- failures that only MATSENSE shows (CARLA's sensor model hides them);
- failures that only UNIFORM / RAW show (artifacts of the sensor model: false failures).

## System under test (built here, minimal, fixed before the runs)
- Sensor: config/phase1_kitti.yaml LiDAR (KITTI-like, 10 Hz, 1.73 m) plus the semantic LiDAR for the
  association, as in the detector replication.
- Perception: SFA3D, KITTI weights unchanged, peak_thresh 0.2, input as in phase2/sfa_detect.py
  (y negated, returns < 3 m dropped, one global intensity factor k).
- Perception B (Autoware): the official Autoware Universe node lidar_apollo_instance_segmentation, which
  reads intensity (use_intensity_feature, true by default), with its released HDL-64 model and default
  parameters; nothing of it is retrained, re-tuned or changed. It runs in WSL2 (Ubuntu 22.04, ROS 2
  Humble) on ROS 2 bags of the recorded passes, offline; no CARLA-Autoware bridge, so no client/server
  version issue. Intensity is given in Autoware's 0-255 convention: 255 x k x I, same k as SFA3D.
  Its car-labelled objects feed the same AEB rule (object centre in the corridor). Only the perception
  module is Autoware's: planning and control are the AEB below. If the Autoware installation is not
  possible on this machine (virtualization, GPU), perception B is dropped and reported as not run.
- Decision (AEB): brake if a car detection has its centre in the ego corridor (0 < x, |y| <= 1.6 m)
  and x <= v^2 / (2 a) + v * t_lat + 3 m, with a = 6 m/s^2 and t_lat = 0.2 s (detection + actuation).
  Once triggered, the brake latches until standstill (standard AEB behaviour). One detection triggers.
- Ego: kinematic (physics off, moved along the lane centre at constant speed until the brake, then
  constant deceleration a). Collision: the ego's box overlaps the target's box (geometric, from the
  actors' bounding boxes), before the ego stops. Severity: speed at first overlap.

These parameters are not tuned after seeing any result.

## Why a single drive-through pass is exact (and how it is checked)
With a kinematic ego and a latched brake, the poses before the trigger are the same in every mode, and
the outcome depends only on the trigger frame. So each scenario instance is driven once without braking
(up to the no-brake collision time), every frame is recorded, and the modes, the detector and the AEB
are applied offline; the stop and the collision are then computed kinematically from the trigger frame.
The SFA3D part needs no Autoware and runs first; perception B runs later on the same recorded passes.
Gates, run before the main batch:
1. Determinism: one instance driven twice gives identical point clouds (same xyz, same intensity).
2. Equivalence: 10 instances (first 10 in run order, MATSENSE and UNIFORM, k 0.30) run truly closed loop,
   with the ego braking in the simulator; outcome, trigger frame and stop position must match the
   offline result. If either gate fails, the shortcut is dropped and every run is fully closed loop.

## Scenarios
Per site (see below), with 25 parked vehicles as in phase 1 but only outside the ego corridor
(|lateral| > 3 m along the path), seed 7:
- S0 empty lane, ego at 30 and 50 km/h, 80 m: no target (measures phantom braking).
- S1 stopped car in the ego lane, centred; ego starts 70 m before it.
- S2 stopped car protruding into the lane: lateral offset 0.8 m towards the kerb.
- S3 lead car at the ego's speed, 25 m ahead, braking at 6 m/s^2 to a stop 2 s after the start.
S1 to S3 at 30 and 50 km/h with 4 target blueprints: vehicle.tesla.model3, vehicle.toyota.prius,
vehicle.mini.cooper_s, vehicle.nissan.patrol (a missing blueprint is replaced by the next one listed,
recorded). Per site: 2 (S0) + 3 x 2 x 4 = 26 instances.

Sites: per map, 5 lane starts. Spawn points are visited in index order from round(N/5) with stride
round(N/5) (wrapping); a spawn point is accepted when the lane ahead is free of junctions and bends
(heading change < 5 deg) for 100 m. Maps (opened by hand): stage A Town03, Town10HD; stage B Town05,
Town01. Stage B runs only if stage A's gates passed; it is not conditional on stage A's results.

## Modes and k
RAW, UNIFORM, MATSENSE, SHUFFLED (phase1/modes.py, per frame, profile v4, nominal). Every mode gets the
same detector input except the intensity. k = 0.30 primary, k = 0.50 sensitivity. No other k.

## Outcomes and analysis
Per instance, mode and k: collision (yes / no), impact speed, trigger distance; for S0, phantom brake.
- Unit of replication: the site (stage A: 10, all stages: 20). Per site: collisions in MATSENSE minus
  collisions in the control, over its 24 S1-S3 instances.
- Primary contrasts: MATSENSE - UNIFORM and MATSENSE - SHUFFLED, collisions, k 0.30, for each perception
  (SFA3D, Autoware). Test: exact Wilcoxon signed-rank over sites (two-sided); Holm correction over the
  4 primary tests (2 perceptions x 2 contrasts). Also reported: sign count, total discordant instances in each
  direction (the failures that change with the materials), each listed by scenario.
- Secondary: impact speed among collisions, phantom brakes (S0), UNIFORM - RAW (the level effect),
  and everything at k 0.50.
- Reported as is: if the primary contrasts show no difference, the result is negative and is reported as
  such; discordant instances are still listed.

## Limits stated in advance
Precedents for an ADAS feature as system under test: Ben Abdessalem et al. (ASE 2016, ICSE 2018,
ASE 2018); simulator choice changing test outcomes: Borg et al. (cross-simulator replication).
The safety function is minimal and built here; it stands for "a system whose perception reads intensity",
not for a production ADS. One detector, scenes with static or scripted actors, nominal weather, k chosen
for the domain gap (not calibrated to real data). The result is about the effect of the sensor model on
test outcomes, not about the realism of the simulated intensity.

## Scripts (to be written; outputs under data/, never overwritten)
- phase3/aeb_scenarios.py: site selection and the instance list for the open map (JSON, before any drive).
- phase3/aeb_drive.py: one no-brake pass per instance, recording LiDAR, semantic LiDAR and actor boxes.
- phase3/aeb_eval.py: modes, SFA3D, AEB and outcome per mode and k, offline.
- phase3/aeb_to_bags.py and phase3/aeb_autoware.sh: per mode and k, ROS 2 bags of the recorded passes;
  in WSL2, lidar_apollo_instance_segmentation on each bag, objects saved; then the same AEB evaluation.
- phase3/aeb_closed_loop_check.py: the two gates.
- phase3/pool_aeb.py: the analysis above.

## Amendments before any run (2026-12-01, found while writing the code, no data acquired yet)
1. Trigger distance reference. As written, x was the detection centre in the sensor frame (ego centre):
   with a perfect detector the bumper gap at the trigger would be about 4.7 m shorter than intended and
   even perfect perception would collide. The rule uses the bumper gap instead:
   gap = x - l_det / 2 - ego_front (ego_front = the ego box's front from its origin) and the AEB brakes
   when gap <= v^2 / (2 a) + v * t_lat + 3 m. With a perfect detector the residual gap is >= 1.6 m.
2. S3 initial distance. With the lead 25 m ahead the rule fires at the first frame (following distance
   below the threshold at 50 km/h), before the lead brakes. The lead starts 40 m ahead (centre to centre).
3. Gate 3 (oracle): with the ground-truth target box as the only detection, no S1-S3 instance collides.
   It checks the geometry and the kinematics, not the perception.
4. Site fallback: the 5 candidates are round(N/5) * j mod N, j = 1..5; a rejected candidate is replaced
   by the next spawn index (+1, +2, ...) up to round(N/5) - 1 tries; replacements are recorded.
5. Storage: per frame the LiDAR (xyz, intensity) and the association result (tag, matched) are stored,
   not the semantic cloud; the modes are computed offline from these, as make_modes.py does.
6. Sites through junctions (2026-12-01, after Town03's site selection, before any evaluation). With the
   no-junction rule Town03 gave 1 site out of 5 (130 candidates rejected for a junction, 85 for a split
   within 100 m): its blocks are shorter than the scenarios need. A path may now cross junctions on the
   straightest successor; the heading change < 5 deg over 100 m and the driving-lane condition still
   hold. The first Town03 attempt (data/aeb_town03, 1 site, 2 complete passes, never evaluated) is kept
   as it is and not used; every map is run with this rule into data/aeb_<town>_r2.
7. Gate 1 failed on Town10HD (2026-12-01; decided with the user, no outcome looked at): a re-drive of the
   first instance differs in 2 of 97 frames (about 20% of the points in those frames, all directions:
   sensor timing in CARLA, not a moving object). Gate 1 passed on Town03; gate 2 matched 20/20 on both
   maps. The offline shortcut is KEPT, instead of the fully closed-loop fallback: every mode is applied to
   the same recorded cloud, so the modes stay exactly paired, whereas closed-loop runs would add CARLA's
   sensor noise independently to each mode. The noise is measured and reported instead: per map, 10
   instances (every round(n/10)-th in run order, starting from the first) are driven again; reported are
   the frames that differ and, after the same offline evaluation, the outcomes (trigger frame, collision)
   that change, per mode and k. If outcomes change, the main results are reported with that rate as the
   run-to-run noise of a single pass.
   Also: a target that cannot be spawned (S2 into a kerb object) makes the instance "not run", recorded
   (failed.json) and excluded; the site keeps its other instances.
8. Spawn fixes (2026-12-01, Town10HD, no outcome involved). (a) At site p99 the S2 target (0.8 m to the
   right, next to the shoulder) failed CARLA's spawn check at 0.5 m above the road and passes at 1.0 m;
   the target alone now tries 0.5, 1.0, 2.0 m before being placed on the road (same final pose; parked
   vehicles keep 0.5 m so the scenes of a site do not change). (b) The ego of that failed instance stayed
   in the world (an actor spawned in synchronous mode and destroyed before any tick survives the
   destroy) and made the following 15 p99 instances fail at the ego spawn. The cleanup now ticks,
   destroys in one batch, checks, and stops the run if anything is left. The 16 p99 S2/S3 failure records
   are moved to passes_not_run_archive/ and those instances are driven again. While the leftover stood
   at the p99 start (>= 99 m from the other sites' paths), the gates (site p33) and the p127 passes ran.
