#!/bin/bash
set -eo pipefail
unset LD_LIBRARY_PATH
here=$(cd "$(dirname "$0")" && pwd)
cd "$HOME/rmul-nav44-1229"
source env44.sh
cd "$here"
export FASTRTPS_DEFAULT_PROFILES_FILE="$here/fastdds_8mb.xml"
export D=$(ros2 pkg prefix livox_ros_driver2)/lib/livox_ros_driver2/livox_ros_driver2_node
export L=$(ros2 pkg prefix point_lio)/lib/point_lio/pointlio_mapping
export stage
test -x "$D";test -x "$L"
test ! -e supervisor.pid || { echo 'Use a fresh session directory.';exit 1; }
sha256sum -c files.sha256 > verify.log
echo $$ > supervisor.pid
exec python3 -Bu start.py
