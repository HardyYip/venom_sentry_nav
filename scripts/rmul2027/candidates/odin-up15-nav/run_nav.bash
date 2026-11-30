#!/usr/bin/env bash
set -euo pipefail
if [[ ${1:-} == --regression ]]; then
    shift
    cd -- "$(dirname -- "${BASH_SOURCE[0]}")/native-nav"
    round="nav-$(date +%Y%m%d-%H%M%S-%N)"
    python3 run-round.py "$round"
    python3 audit.py "$round"
    printf '结果保存在 %s/%s/audit.json\n' "$PWD" "$round"
    exit 0
fi
here=$(cd "$(dirname "$0")" && pwd)
export PB_NAV_BACKEND="$here/native-nav/evaluate.py"
export PB_NAV_SAMPLE="$here/native-nav/nav-round-01/headon-01"
export PB_SMOOTHER_INPUT=nav_cmd
exec "$here/../pb-default-zones/run_nav.bash" "$@"
