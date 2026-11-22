# Sourced by common/scripts/run.sh. Needs STAGE_DIR.
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
COMMON="$REPO/common"
CONFIG="${PD_CONFIG:-$STAGE_DIR/configs/stage.toml}"
export PYTHONPATH="$COMMON/src${PYTHONPATH:+:$PYTHONPATH}"
if [[ -n ${PD_PYTHON:-} ]]; then PY=$PD_PYTHON
elif [[ -x $REPO/.venv/bin/python ]]; then PY=$REPO/.venv/bin/python                 # Jetson
elif [[ -x $REPO/concept_design/.venv/bin/python ]]; then PY=$REPO/concept_design/.venv/bin/python  # sim PC
else PY=python3; fi
mkdir -p "$STAGE_DIR/logs"
