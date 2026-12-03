#!/usr/bin/env bash
# Check B on Guerickestraße (config/twin_check_plan.md). Waits up to 1 h for the user to open `fortiss`,
# simulates the first 3 test bags and a 5-scan repeat, checks the gates, and stops if they fail.
# Otherwise simulates the rest and runs the analysis.
set -u
cd "$(dirname "$0")/.."
PCLA=/c/Users/debor/miniconda3/envs/PCLA/python.exe
R=data/twin_check
for i in $(seq 1 360); do
  m=$($PCLA -c "import carla;c=carla.Client('127.0.0.1',2000);c.set_timeout(5);print(c.get_world().get_map().name.split('/')[-1])" 2>/dev/null | tail -1)
  [ "$m" = "fortiss" ] && break
  sleep 10
done
[ "$m" = "fortiss" ] || { echo "TIMEOUT waiting for fortiss"; exit 1; }
echo "fortiss open $(date +%H:%M)"
[ -f $R/registration.json ] || { echo "STOP: no registration.json (amendment 4)"; exit 1; }
FIRST3=$(ls $R/real/*.npz | sort | head -3 | xargs -n1 basename | sed 's/\.npz$//')
$PCLA phase3/twin_simulate.py --real $R/real --out $R/sim --registration $R/registration.json --bags $FIRST3 || exit 1
B1=$(echo $FIRST3 | cut -d' ' -f1)
$PCLA phase3/twin_simulate.py --real $R/real --out $R/sim_repeat --registration $R/registration.json --bags $B1 --scans 5 || exit 1
$PCLA phase3/twin_analyze.py gates $R | tail -25
grep -q '"pass": true' <(tail -2 $R/gates.json) || { echo "GATES FAIL: stop"; exit 2; }
$PCLA phase3/twin_simulate.py --real $R/real --out $R/sim --registration $R/registration.json || exit 1
echo "CARLA FREE $(date +%H:%M)"
$PCLA phase3/twin_analyze.py analyze $R > $R/analyze.log 2>&1; tail -45 $R/analyze.log
echo "DONE $(date +%H:%M)"
