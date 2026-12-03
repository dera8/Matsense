#!/usr/bin/env bash
# Acquire and score detector sequences for the map that is open in CARLA (config/detector_plan.md).
#   bash run_detector_sequences.sh <Town> <spawn_index> [<spawn_index> ...]
# Per start point: config variant -> acquire_parts_check.py -> make_modes.py -> check_invariants.py
# -> sfa_detect.py (k 0.30, 0.50) -> compare_sfa.py. Existing outputs are never overwritten (every
# script refuses); a start point whose sequence folder exists is skipped.
set -u
cd "$(dirname "$0")/.."
PCLA=/c/Users/debor/miniconda3/envs/PCLA/python.exe
SAM3=/c/Users/debor/miniconda3/envs/sam3/python.exe
SFA=C:/Users/debor/Desktop/carla/SFA3D
TOWN="$1"; shift
mkdir -p data/run_configs
for IDX in "$@"; do
  NAME="${TOWN,,}_kitti_s${IDX}"
  SEQ="data/seq_${NAME}"; PAIR="data/paired_${NAME}"
  if [ -e "$SEQ" ]; then echo "[skip] $SEQ exists"; continue; fi
  CFG="data/run_configs/${NAME}.yaml"
  $PCLA - "$TOWN" "$IDX" "$CFG" <<'EOF'
import sys, yaml
town, idx, out = sys.argv[1], int(sys.argv[2]), sys.argv[3]
c = yaml.safe_load(open("config/phase1_kitti.yaml", encoding="utf-8"))
c["scene"]["town"] = town
c["scene"]["poses"]["spawn_index"] = idx
c["modes"]["profile"] = "../../../campaign/config/profile_realbag_empirical_v4.json"
yaml.safe_dump(c, open(out, "w", encoding="utf-8"), sort_keys=False)
EOF
  echo "=== $NAME"
  $PCLA phase1/acquire_parts_check.py --config "$CFG" --out "$SEQ" --every 1 2>&1 | grep -v "^INFO" | tail -2 || continue
  [ -e "$SEQ/manifest.json" ] || { echo "[fail] acquisition $NAME"; continue; }
  $PCLA phase1/make_modes.py --sequence "$SEQ" --config "$CFG" --out "$PAIR" 2>&1 | tail -1
  $PCLA phase1/check_invariants.py "$PAIR" 2>&1 | tail -1
  for K in 0.30 0.50; do
    $SAM3 -W ignore phase2/sfa_detect.py "$PAIR" --sfa "$SFA" --mount-z 1.73 --min-range 3.0 \
        --intensity-scale $K --tag _k$K 2>&1 | grep -E "MATSENSE |UNIFORM|SHUFFLED |RAW"
    PYTHONIOENCODING=utf-8 $SAM3 -W ignore phase2/compare_sfa.py "$PAIR" --sequence "$SEQ" --sfa-dir sfa_k$K > /dev/null 2>&1
  done
done
