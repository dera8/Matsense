# SFA3D detector replication: summary (plan: config/detector_plan.md)

12 new sequences, 4 maps x 3 start points (Town03 66/132/198, Town10HD 39/78/116, Town05 76/151/226,
Town01 64/128/191), 150 frames each, invariants PASS in all 12. The first sequence (paired_kitti_001)
is reported in detector_pooled.md but excluded from the test. Town01 s128 and s191 have 15 and 16 static
vehicles (not 25): the map had no more free spawn points. Town10HD s78 was re-acquired after an Unreal
crash had left an empty folder (0 frames), which was removed.

Outcome: recorded vehicles detected per frame. Unit: sequence (n = 12). Exact Wilcoxon signed-rank;
where a sequence difference is exactly 0, scipy falls back to the normal approximation (marked ~).

| contrast | k 0.30 (primary) | k 0.50 (sensitivity) |
|---|---|---|
| MATSENSE - UNIFORM | +0.134, 12/12 positive, p = 0.0005 | +0.037, 12/12 positive, p = 0.0005 |
| MATSENSE - SHUFFLED | +0.178, 12/12 positive, p = 0.0005 | +0.007, 5+ / 6-, p = 0.72 (~) |
| SHUFFLED - UNIFORM | -0.043, 2+ / 9-, p = 0.05 (~) | +0.030, 9+ / 2-, p = 0.033 |
| UNIFORM - RAW | +0.289, 12/12 positive, p = 0.0005 | +0.242, 12/12 positive, p = 0.0005 |

Reading:
- At the primary k, the material assignment raises the detected vehicles over both level-matched,
  material-blind controls in every sequence of every map.
- At k 0.50 the advantage over UNIFORM persists but is about 4x smaller, and the advantage over SHUFFLED
  disappears (SHUFFLED itself beats UNIFORM there). The effect depends on how far CARLA's intensity
  sits from the detector's training range: it is a property of this detector-input pairing, not of
  MatSense alone.

Limits: one detector (SFA3D, KITTI weights unchanged), one global intensity factor chosen for the
domain gap, static scenes, a vehicles-only outcome. This measures the operator's effect on a detector;
it is not evidence that the simulated intensity is realistic.
