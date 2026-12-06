#!/usr/bin/env bash
# Repeat the SITL fault suite against the real PX4 SITL (headless Gazebo), unattended.
# Each round: start supervisor + mission, take off, OFFBOARD, run the fault scenarios that
# leave the vehicle flying, then ONE flight-ending scenario (odd rounds rc_loss, even rounds
# kill_switch). The simulator is restarted every RESTART_EVERY rounds (default 1: after the
# first round in a session PX4 refused to arm with "Resolve system health failures first").
# Close QGroundControl first.
#   bash tests/long/sitl_repeat.sh [ROUNDS]
# Optional:
#   SCENARIOS="rc_loss"        run only these scenarios each round (default: the suite above)
#   NO_REQUESTER="rc_loss"     run these with no mission running, so fault_inject's stand-in
#                              hover requester must carry the scenario (the case that failed
#                              2/20 when the mission had exited after a latch)
set -uo pipefail
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
S="$ROOT/generated/SITL/scripts"
ROUNDS=${1:-20}
RESTART_EVERY=${RESTART_EVERY:-1}
OUT="${SITL_OUT:-$ROOT/logs/experiments/sitl_repeat}"
mkdir -p "$OUT"
# the ROS environment puts its own gz CLI first in PATH; point it at the system Gazebo config
export GZ_CONFIG_PATH=${GZ_CONFIG_PATH:-/usr/share/gz}
export PD_LOGS_DIR="$OUT/run"
mkdir -p "$PD_LOGS_DIR"
SIM_PID=

stop_bg() { for p in "$@"; do [[ -n $p ]] && kill -- -"$p" 2>/dev/null; done; sleep 1
            for p in "$@"; do [[ -n $p ]] && kill -KILL -- -"$p" 2>/dev/null; done; true; }
kill_sim() {   # a leftover PX4 / Gazebo from an earlier run makes the new PX4 refuse to arm
  pkill -f 'SITL/scripts/sim[.]sh' 2>/dev/null; pkill -f 'gz sim' 2>/dev/null; pkill -f 'bin/px4' 2>/dev/null
  for _ in $(seq 30); do pgrep -f 'gz sim|bin/px4' >/dev/null || return 0; sleep 1; done
  pkill -KILL -f 'gz sim' 2>/dev/null; pkill -KILL -f 'bin/px4' 2>/dev/null; sleep 2
}
# supervisor / mission are tracked by the pid files they write themselves
alive() { local pid; pid=$(cat "$PD_LOGS_DIR/$1.pid" 2>/dev/null) && kill -0 "$pid" 2>/dev/null; }
stop_role() {
  local pid; pid=$(cat "$PD_LOGS_DIR/$1.pid" 2>/dev/null) || return 0
  kill "$pid" 2>/dev/null; for _ in $(seq 30); do kill -0 "$pid" 2>/dev/null || break; sleep .2; done
  kill -KILL "$pid" 2>/dev/null; rm -f "$PD_LOGS_DIR/$1.pid"; true
}
start_supervisor() {
  stop_role supervisor
  bash "$S/supervisor.sh" >> "$OUT/supervisor-$1.log" 2>&1 &
  for _ in $(seq 40); do alive supervisor && break; sleep .25; done; sleep 2
}
start_mission() {
  stop_role requester
  bash "$S/mission.sh" >> "$OUT/mission-$1.log" 2>&1 &
  for _ in $(seq 40); do alive requester && break; sleep .25; done; sleep 1
}
start_sim() {
  stop_bg "$SIM_PID"; kill_sim
  setsid bash -c "sleep infinity | PD_HEADLESS=1 bash '$S/sim.sh'" > "$OUT/sim-$1.log" 2>&1 &
  SIM_PID=$!
  for _ in $(seq 120); do
    timeout 4 bash "$S/pilot.sh" status > "$OUT/status.tmp" 2>&1 && grep -q "pos" "$OUT/status.tmp" && break
    sleep 2
  done
  sleep 20                                   # EKF / GPS settle
}
cleanup() { stop_role requester; stop_role supervisor; stop_bg "$SIM_PID"; kill_sim; }
trap cleanup EXIT
trap 'exit 130' INT TERM

echo "round,scenario,result,detail" > "$OUT/results.csv"
for r in $(seq "$ROUNDS"); do
  (( (r - 1) % RESTART_EVERY == 0 )) && { echo "== round $r: (re)starting simulator"; start_sim "$r"; }
  echo "== round $r $(date +%T)"
  start_supervisor "$r"
  (( r % 2 )) && last=rc_loss || last=kill_switch
  for sc in ${SCENARIOS:-bogus_request fence_push pilot_override tracker_freeze tracker_kill \
            supervisor_freeze gps_loss supervisor_kill $last}; do
    # fresh requester for every scenario (the mission exits when the supervisor latches),
    # unless this scenario must run on the stand-in hover alone
    if [[ " ${NO_REQUESTER:-} " == *" $sc "* ]]; then stop_role requester; else start_mission "$r"; fi
    # failsafes may have landed the drone: take off again if needed
    if ! bash "$S/pilot.sh" status 2>/dev/null | grep -q "'in_air': True"; then
      ok=0
      for _ in 1 2 3; do
        bash "$S/pilot.sh" takeoff >> "$OUT/pilot-$r.log" 2>&1 && { ok=1; break; }
        sleep 3
      done
      (( ok )) || { echo "$r,$sc,FAIL,takeoff failed (see pilot-$r.log)" >> "$OUT/results.csv"; continue; }
      sleep 2
    fi
    echo "--- $sc" >> "$OUT/faults-$r.log"
    timeout 180 bash "$S/faults.sh" --observer udpin:0.0.0.0:14550 "$sc" >> "$OUT/faults-$r.log" 2>&1
    line=$(grep -E "^  (PASS|FAIL)  $sc " "$OUT/faults-$r.log" | tail -1)
    if [[ -n $line ]]; then
      echo "$line" | awk -v r="$r" '{s=$2; res=$1; $1=$2=""; sub(/^ +/,""); gsub(/,/,";"); print r","s","res","$0}' >> "$OUT/results.csv"
    else
      echo "$r,$sc,FAIL,no result (timeout or crash; see faults-$r.log)" >> "$OUT/results.csv"
    fi
    alive supervisor || start_supervisor "$r"
  done
  stop_role requester; stop_role supervisor
  bash "$S/pilot.sh" land >> "$OUT/pilot-$r.log" 2>&1; sleep 25
  bash "$S/pilot.sh" disarm >> "$OUT/pilot-$r.log" 2>&1; sleep 3
  tail -n +2 "$OUT/results.csv" | awk -F, '{t++; if($3=="PASS")p++} END{printf "   so far: %d/%d PASS\n", p, t}'
done
python3 - "$OUT" <<'PY'
import csv, sys, collections, pathlib
out = pathlib.Path(sys.argv[1]); rows = list(csv.DictReader(open(out / 'results.csv')))
by = collections.defaultdict(lambda: [0, 0])
for r in rows:
    by[r['scenario']][0] += r['result'] == 'PASS'; by[r['scenario']][1] += 1
md = ['# SITL repeated fault suite (real PX4 SITL)', '', '| scenario | pass / runs |', '|---|---|']
md += [f'| {k} | {p} / {n} |' for k, (p, n) in by.items()]
fails = [r for r in rows if r['result'] != 'PASS']
md += ['', f'failures: {len(fails)}'] + [f'- round {r["round"]} {r["scenario"]}: {r["detail"]}' for r in fails[:50]]
(out / 'summary.md').write_text('\n'.join(md) + '\n'); print('\n'.join(md))
PY
