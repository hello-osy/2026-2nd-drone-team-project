#!/usr/bin/env bash
# HITL fault suite on the Jetson (no observer link: confirm PX4 modes in QGC / ULog).
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
exec "$ROOT/generated/HITL/scripts/faults.sh" "$@"
