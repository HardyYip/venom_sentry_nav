#!/usr/bin/env bash
set -euo pipefail
dest=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
role=${1:?Expected test stage}
[[ "$role" =~ ^[a-z0-9-]+$ ]]
shift
render=${RMUL_TEST_RENDER:-gpu}
headless_nvidia=0
case "$render" in
    gpu) headless_nvidia=1 ;;
    software) ;;
    *) printf 'Unsupported renderer: %s\n' "$render" >&2; exit 2 ;;
esac
export RMUL_WORKSPACE="$(dirname "$dest")/workspace"
export RMUL_STORAGE_HOST_ROOT=/mnt/d
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=195 IGN_IP=127.0.0.1
export IGN_PARTITION=dual_mid_1216
export RMUL_NAV_SENSOR_ONLY=1 RMUL_NAV_RENDER_LOD=1
export OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1 LP_NUM_THREADS=2
export PYTHONDONTWRITEBYTECODE=1
export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
export run="$dest"
export evidence="$RMUL_ROUND_ROOT"
mkdir "$evidence/$role"
exec 9>/tmp/rmul-fixed-moving-20261120.lock
flock -n 9
set +e
(
        cd "$RMUL_WORKSPACE"
        set +u
        set -eo pipefail
        ulimit -c 0

        source /opt/ros/humble/setup.bash
        source install/setup.bash

        export RMUL_TEST_ARTIFACT_ROOT=$evidence/$role
        export RMUL_STORAGE_STATE_DIR=$RMUL_TEST_ARTIFACT_ROOT/storage-state
        export RMUL_MID_ODIN_INITIAL_VIEW=1 RMUL_SENSOR_PROFILE=cad-mid-odin RMUL_MID_ODIN_VIEW=1 RMUL_MID_ODIN_CLEAN_SHUTDOWN=1
        export RMUL_MID_GEOMETRIC_GUARD=1 RMUL_MID_ODIN_C072_FULL=1 RMUL_C072_TRANSFER_ROOT="$run" RMUL_MID_ODIN_C072_COSTMAP=1
        export RMUL_IMU_RECOVERY=1 RMUL_MID_ODIN_C072_LOCAL_PREDICTION=1
        export RMUL_MID_ODIN_C072_SWEPT_CLEARANCE=1
        export RMUL_ODIN_BOUNDED_SOURCE_TF=1
        export RMUL_ODIN_PLANAR_RETURNS=1
        export RMUL_MID_ODIN_SIM_SPEED_MPS=2.00
        scripts=$RMUL_WORKSPACE/src/pb2025_sentry_nav/scripts/rmul2027
        export RMUL2027_DDS_PROFILE="$run/source/fastdds_local_64m.xml"
        source "$scripts/configure_dds.sh"
        if [ "$role" = moving-standard ]; then
            fixture=$scripts/run_mid_odin_moving_acceptance.py
            set -- --fixed-acceptance "$run/fixed-acceptance.json" --complete-round --render-mode "$render" "$@"
        elif [[ "$role" = moving-diagnostic* ]]; then
            fixture=$scripts/run_mid_odin_moving_acceptance.py
            set -- --diagnostic-one-case --render-mode "$render" "$@"
        else
            fixture=$scripts/run_mid_odin_fixed_acceptance.py
            set -- --render-mode "$render" "$@"
        fi
        exec python3 -u "$fixture" --launcher "$scripts/start_cad_mid_odin_initial_tf_20261121.sh"           --record-dir "$RMUL_TEST_ARTIFACT_ROOT/cases" --test-decision-permit           --params-file "$run/params.yaml" "$@"
) > "$evidence/$role/run.log" 2>&1
code=$?
echo "$code" > "$evidence/$role/exit-code.txt"
exit "$code"
