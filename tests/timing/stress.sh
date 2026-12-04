#!/usr/bin/env bash
# Loop timing under CPU/memory load (run on the sim PC and on the Jetson, record the output).
#   tests/timing/stress.sh [seconds]
# Needs: stress-ng (sudo apt install stress-ng). Optional: cyclictest (sudo apt install rt-tests).
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SECS=${1:-30}
command -v stress-ng >/dev/null || { echo 'install stress-ng first'; exit 1; }
echo "== OS scheduling latency (cyclictest, ${SECS}s) =="
if command -v cyclictest >/dev/null; then
  cyclictest -m -p 80 -i 1000 -D "${SECS}s" -q | tail -3 &   # needs: sudo setcap cap_sys_nice,cap_ipc_lock+ep (tests/long/setup_once.sh)
  CT=$!
fi
echo "== supervisor loop under stress-ng (all CPUs + memory) =="
stress-ng --cpu "$(nproc)" --vm 2 --vm-bytes 50% --timeout "${SECS}s" --quiet &
ST=$!
PD_TIMING_SECONDS=$((SECS - 5)) "$ROOT/tests/run.sh" timing
wait $ST || true
[[ -n ${CT:-} ]] && wait $CT || true
