#!/usr/bin/env bash
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
export PB_NAV_BACKEND="$here/native-nav/evaluate.py"
export PB_NAV_SAMPLE="$here/native-nav/full-rerun-1795757044818/headon-01"
export PB_SMOOTHER_INPUT=profiled_nav_cmd
exec "$here/../pb-default-zones/run_nav.bash" "$@"
