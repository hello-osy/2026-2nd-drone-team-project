#!/usr/bin/env bash
# Write this stage's configs/px4-*.params into PX4 (dry run unless --write; refuses while armed)
exec "$(dirname "$0")/../../common/scripts/run.sh" "$(dirname "$0")/.." params "$@"
