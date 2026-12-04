#!/usr/bin/env bash
# Runs the repository test suite (tests/) against this generated/ tree.
set -eo pipefail
GEN="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
exec "$(dirname "$GEN")/tests/run.sh" "$@"
