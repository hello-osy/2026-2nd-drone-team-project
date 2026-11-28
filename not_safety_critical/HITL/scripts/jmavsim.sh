#!/usr/bin/env bash
# Sim PC (Pixhawk HITL): jMAVSim physics talking to the Pixhawk over USB.
# Usage: jmavsim.sh [/dev/ttyACM0]   — close QGC's serial connection first (QGC connects via UDP).
set -eo pipefail
REPO="$(cd "$(dirname "$0")/../../.." && pwd)"     # repository root
DEV=${1:-/dev/ttyACM0}
cd "$REPO/not_safety_critical/concept_design/external/PX4-Autopilot"
exec ./Tools/simulation/jmavsim/jmavsim_run.sh -q -s -d "$DEV" -b 921600 -r 250
