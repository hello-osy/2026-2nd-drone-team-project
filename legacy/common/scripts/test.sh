#!/usr/bin/env bash
# Unit tests + fake-PX4 end-to-end test + validation of every stage config/params file.
set -eo pipefail
STAGE_DIR="$(cd "$(dirname "$0")/.." && pwd)"
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
cd "$COMMON"
exec "$PY" -m unittest discover -s tests -v "$@"
