#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/native-nav"
if [[ ! -x pb/sim_tree || ! -f pb/libbehaviortree_cpp.so ]]; then
    bash pb/build.sh "${BTCPP_PREFIX:?Set BTCPP_PREFIX to the installed BehaviorTree.CPP 4.6.2 prefix}"
fi
if (( $# == 0 )); then set -- central-capture; fi
exec python3 -u run-tests.py "mission-$(date +%Y%m%d-%H%M%S-%N)" "$@"
