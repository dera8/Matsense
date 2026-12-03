# SFA3D detector, effect of the sensing modes (Town03, 150 frames, nominal)

Detector: SFA3D fpn_resnet_18, KITTI weights (github.com/maudzung/SFA3D @0e2f0b6), unchanged; BEV of the
topmost return per cell (height, intensity, density). Sequence seq_town03_kitti_001: KITTI-like LiDAR
(config/phase1_kitti.yaml: 64 ch, +2..-24.8 deg, 1.3 M pts/s, 10 Hz, 1.73 m, CARLA dropoff off),
~128k points/frame, 25 static vehicles. Adaptation, identical in every mode: y negated, returns < 3 m (ego
body) dropped, ONE global intensity factor k (CARLA's native intensity, median 0.96, leaves SFA3D blind:
0.01 detections/frame in every mode; heatmap max 0.02 vs 0.73 with k = 0.3).

Datasets: paired_kitti_001 (make_modes.py: RAW, UNIFORM, MATSENSE, SHUFFLED, SHUFFLED_LEVEL; invariants PASS)
and parts_kitti_001 (make_parts_mode.py: MATSENSE_PARTS, PARTS_SHUFFLED, UNIFORM at the parts level).

Car detections per frame (on vehicle returns; off-vehicle detections <= 0.02/frame in every mode):

| mode | k = 0.30 | k = 0.50 |
|---|---:|---:|
| RAW | 0.45 | 0.07 |
| UNIFORM (level of MATSENSE, no structure) | 0.74 | 0.33 |
| SHUFFLED (factors permuted within range bins) | 0.71 | 0.35 |
| MATSENSE | 1.04 | 0.43 |
| MATSENSE_PARTS | 1.05 | 0.43 |

Paired Wilcoxon on per-frame detected actors (frames differing):
- MATSENSE vs UNIFORM: +0.31 (p 4e-9, 48) at k 0.30; +0.10 (p 0.011, 26) at k 0.50
- MATSENSE vs SHUFFLED: +0.33 (p 3e-9, 49); +0.09 (p 0.028, 32)
- SHUFFLED vs UNIFORM: -0.01 (p 0.67); +0.01 (p 0.68)
- MATSENSE_PARTS vs MATSENSE: +0.01 (p 0.32, 4 frames); 0.00 (p 1)
- UNIFORM vs RAW (level alone): +0.27 (p 4e-8); +0.27 (p 1e-7)

Limits: one sequence, consecutive frames (not independent: p-values are optimistic); recall is low (10-24% of
the ~4.3 vehicles in the window), the detector is out of domain on CARLA; the size of every effect depends on
the chosen k; KITTI-like LiDAR, not the paper's agent LiDAR. Correctness of the operator is checked; realism is not.
