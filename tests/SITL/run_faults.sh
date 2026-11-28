#!/usr/bin/env bash
# SITL fault suite against the real PX4 SITL (observer = GCS port 14550; close QGC first).
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
exec "$ROOT/generated/SITL/scripts/faults.sh" --observer udpin:0.0.0.0:14550 "$@"
