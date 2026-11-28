# Sourced by common/scripts/run.sh (inside generated/). Needs STAGE_DIR.
GEN="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"     # .../generated
PROJECT="$(dirname "$GEN")"                                     # repository root
COMMON="$GEN/common"
CONFIG="${PD_CONFIG:-$STAGE_DIR/configs/stage.toml}"
export PYTHONPATH="$COMMON/src${PYTHONPATH:+:$PYTHONPATH}"
# generated/ is read-only and manifest-checked: never write caches or logs into it.
export PYTHONDONTWRITEBYTECODE=1
export PD_LOGS_DIR="${PD_LOGS_DIR:-$PROJECT/logs/$(basename "$STAGE_DIR")}"
mkdir -p "$PD_LOGS_DIR"
if [[ -n ${PD_PYTHON:-} ]]; then PY=$PD_PYTHON
elif [[ -x $PROJECT/.venv/bin/python ]]; then PY=$PROJECT/.venv/bin/python                     # Jetson
elif [[ -x $PROJECT/legacy/concept_design/.venv/bin/python ]]; then PY=$PROJECT/legacy/concept_design/.venv/bin/python  # sim PC (until concept_design moves)
else PY=python3; fi
