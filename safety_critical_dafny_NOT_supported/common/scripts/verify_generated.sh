#!/usr/bin/env bash
# Runtime gate: refuse to run anything unless generated/ is exactly what build.sh produced.
# Called by run.sh before every role (supervisor, preflight, tracker, ...).
set -euo pipefail
GEN="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
if ! python3 "$GEN/common/scripts/manifest.py" verify "$GEN"; then
  echo 'NO-GO: generated code was modified or is incomplete. Rebuild with ./build.sh (sources' >&2
  echo '       are the only place to make changes), then pull/copy generated/ again.' >&2
  exit 3
fi
