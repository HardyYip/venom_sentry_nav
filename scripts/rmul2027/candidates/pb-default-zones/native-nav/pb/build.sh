#!/usr/bin/env bash
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
prefix=${1:?Pass the BehaviorTree.CPP 4.6.2 install prefix}
c++ -std=c++17 -O2 -I"$prefix/include" "$here/sim_tree.cpp" -L"$prefix/lib" \
  -Wl,-rpath,'$ORIGIN' -lbehaviortree_cpp -o "$here/sim_tree"
cp -L "$prefix/lib/libbehaviortree_cpp.so" "$here/"
