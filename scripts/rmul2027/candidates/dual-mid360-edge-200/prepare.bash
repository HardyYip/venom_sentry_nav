#!/usr/bin/env bash
# Run in an isolated, prebuilt Gazebo 3eb64d3 copy only.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
suite=$(realpath -e "${1:?supply path to isolated suite}")
ws=$(realpath -e "$suite/../workspace")
src="$ws/src/pb2025_sentry_nav/scripts/rmul2027"
test -f "$suite/planner-install/rmul_c072_planner/share/rmul_c072_planner/behavior_trees/navigate_field_refresh.xml"
test -f "$src/behavior_trees/navigate_through_poses_fresh.xml"
cmp "$src/config/cad_mid360_mounts.json" "$here/cad_mid360_mounts.json"
test ! -e "$suite/fixed-acceptance.json"
cd "$src"
patch --dry-run --batch --forward -p1 < "$here/dual-mid.patch"
python3 - "$here" "$suite" "$ws" <<'PY'
import sys,pathlib
here,suite,ws=map(pathlib.Path,sys.argv[1:])
p=(here/'params.yaml.in').read_text().replace('@SUITE@',str(suite)).replace('@WORKSPACE@',str(ws))
(suite/'params.yaml').write_text(p)
PY
patch --batch --forward -p1 < "$here/dual-mid.patch"
cp "$here/run-suite.bash" "$here/run-standard-round.bash" "$suite/"

