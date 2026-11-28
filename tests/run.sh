#!/usr/bin/env bash
# Test suite, run against generated/ (the code that actually flies).
#   tests/run.sh                         unit integration fault_injection timing
#   tests/run.sh unit                    one category
# Dafny proofs run in ./build.sh; SITL/HITL procedures are in tests/SITL, tests/HITL.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
GEN="$ROOT/generated"
"$GEN/common/scripts/verify_generated.sh"
if [[ -n ${PD_PYTHON:-} ]]; then PY=$PD_PYTHON
elif [[ -x $ROOT/.venv/bin/python ]]; then PY=$ROOT/.venv/bin/python
elif [[ -x $ROOT/not_safety_critical/concept_design/.venv/bin/python ]]; then PY=$ROOT/not_safety_critical/concept_design/.venv/bin/python
else PY=python3; fi
export PYTHONPATH="$GEN/common/src" PYTHONDONTWRITEBYTECODE=1
CATS=("$@"); (( ${#CATS[@]} )) || CATS=(unit integration fault_injection timing)
for c in "${CATS[@]}"; do
  echo "=== tests/$c"
  "$PY" -m unittest discover -s "$ROOT/tests/$c" -p 'test_*.py' -v
done
