#!/usr/bin/env bash
# Simulated pilot (refused on real stages): takeoff | offboard | posctl | hold | land | rtl | disarm | status
exec "$(dirname "$0")/../../common/scripts/run.sh" "$(dirname "$0")/.." pilot "$@"
