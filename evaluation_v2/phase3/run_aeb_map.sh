#!/usr/bin/env bash
# One map of the AEB study (config/closed_loop_aeb_plan.md): waits (up to 1 h) for <Town> to be open, then
# sites -> drive-through passes -> offline eval of the first 10 instances -> gates 1-2 (CARLA free after
# this line) -> offline eval of the rest. Every script refuses to overwrite; finished instances are skipped.
#   bash phase3/run_aeb_map.sh Town03
set -u
cd "$(dirname "$0")/.."
PCLA=/c/Users/debor/miniconda3/envs/PCLA/python.exe
SAM3=/c/Users/debor/miniconda3/envs/sam3/python.exe
SFA=C:/Users/debor/Desktop/carla/SFA3D
CFG=config/phase1_kitti.yaml
TOWN="$1"; R="data/aeb_${TOWN,,}${2:-}"   # optional suffix, e.g. _r2
$PCLA - "$TOWN" <<'PY' 2>/dev/null | grep -q OPEN || { echo "TIMEOUT waiting for $TOWN"; exit 1; }
import sys, time, carla
end = time.time() + 3600
while time.time() < end:
    try:
        c = carla.Client("localhost", 2000); c.set_timeout(5)
        if c.get_world().get_map().name.split("/")[-1] == sys.argv[1]:
            print("OPEN"); break
    except Exception:
        pass
    time.sleep(10)
PY
echo "$TOWN open $(date +%H:%M)"
[ -e "$R/scenarios.json" ] || $PCLA phase3/aeb_scenarios.py --town "$TOWN" --out "$R" 2>&1 | grep -v ^INFO
$PCLA phase3/aeb_drive.py --scenarios "$R/scenarios.json" --config $CFG 2>&1 | grep -v ^INFO | grep -E "^\[|Error|STOP" | tail -3
FIRST=$($PCLA -c "import json;print(' '.join(i['id'] for i in json.load(open('$R/scenarios.json'))['instances'][:10]))")
$SAM3 -W ignore phase3/aeb_eval.py "$R" --config $CFG --sfa $SFA --only $FIRST 2>&1 | grep -E "^\[|Error" | tail -2
[ -e "$R/gates/gates.json" ] || $PCLA phase3/aeb_closed_loop_check.py "$R" --config $CFG --sfa $SFA 2>&1 | grep -E "^gate [12] (PASS|FAIL)|PASS, gate|FAIL|Error"
echo "CARLA FREE $(date +%H:%M)"
$SAM3 -W ignore phase3/aeb_eval.py "$R" --config $CFG --sfa $SFA 2>&1 | grep -E "^\[|Error" | tail -2
echo "DONE $TOWN $(date +%H:%M)"
