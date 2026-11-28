#!/usr/bin/env bash
# Sim PC: reuse concept_design's PX4 / Gazebo / venv, add the safety-layer packages.
set -eo pipefail
REPO="$(cd "$(dirname "$0")/../../.." && pwd)"     # repository root (script runs from generated/)
CD="$REPO/not_safety_critical/concept_design"
if [[ ! -d $CD/external/PX4-Autopilot/build/px4_sitl_default || ! -x $CD/.venv/bin/python ]]; then
  echo "concept_design is not set up yet. Run first:  bash $CD/setup.sh"; exit 1
fi
"$CD/.venv/bin/python" -m pip install -r "$REPO/generated/common/requirements.txt"
echo 'OK. Next: bash tests/run.sh'
