# Detector replication plan (fixed 2026-11-30, before any new sequence is acquired)

Question: with an intensity-reading detector (SFA3D, KITTI weights, unchanged), does MATSENSE yield
more detected vehicles than the two level-matched material-blind controls, beyond the first sequence
(seq_town03_kitti_001)?

Sequences: config/phase1_kitti.yaml (KITTI-like LiDAR, 150 frames, 25 static vehicles), new start points:
- Town03: spawn indices 66, 132, 198 (the first sequence used 1)
- other maps, opened by hand, 3 start points each at round(N/4), round(N/2), round(3N/4) of the map's
  N spawn points: Town10HD, Town05, Town01 (as many as the session allows, in this order)
A sequence that ends early (fewer than 100 poses) is kept and reported, not replaced.

Modes: make_modes.py (RAW, UNIFORM, MATSENSE, SHUFFLED, SHUFFLED_LEVEL); invariants must PASS, otherwise
the sequence is excluded and reported. Vehicle parts are not repeated (no effect on the first sequence).

Detector input, identical in every mode: y negated, returns < 3 m dropped, one global intensity factor.
Primary k = 0.30; secondary k = 0.50 (sensitivity only). No other k is run.

Outcome: recorded vehicles detected per frame (car detection centre within 2 m of the box centre, box in
SFA3D's windows). Primary contrasts: MATSENSE - UNIFORM and MATSENSE - SHUFFLED.
Per sequence: mean per-frame difference and the paired Wilcoxon p (frames are consecutive: p is optimistic).
Across sequences (the unit that counts): the per-sequence mean differences, their sign count, and a
Wilcoxon signed-rank test over sequences (exact). The first sequence is reported but EXCLUDED from the
across-sequence test, since it motivated the hypothesis.
