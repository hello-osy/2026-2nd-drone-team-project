#!/usr/bin/env bash
exec "$(dirname "$0")/../../common/scripts/run.sh" "$(dirname "$0")/.." supervisor "$@"
