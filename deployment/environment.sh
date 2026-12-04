#!/usr/bin/env bash
export ATLAS_ROOT="${ATLAS_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)}"
workspace="$ATLAS_WORKSPACE"
if [[ -z "$workspace" ]]; then
    workspace="$ATLAS_ROOT"
    while [[ "$workspace" != / && ! -d "$workspace/src/control_center_navigation" ]]; do
        workspace="$(dirname "$workspace")"
    done
    [[ "$workspace" != / ]] || { echo "请设置 ATLAS_WORKSPACE 指向机器人工作区" >&2; return 1; }
fi
factory="${ATLAS_FACTORY_ROOT:-$HOME/autolife-v3}"
factory_cfg="${ATLAS_FACTORY_CONFIG:-$HOME/autolife_config_v3}"
set -a
source "$factory_cfg/robot.env"
set +a
source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
source "$factory/lib/ros/local_setup.bash"
if [[ -f "$workspace/install/local_setup.bash" ]]; then source "$workspace/install/local_setup.bash"; fi
export CYCLONEDDS_URI="file://$factory_cfg/cyclonedds.xml"
export AUTOLIFE_CONFIG_DIR="$factory_cfg" AUTOLIFE_SDK_CONFIG_DIR="$factory_cfg" AUTOLIFE_NATIVE_LIB_DIR="$factory/lib"
export ATLAS_VENDOR_PYTHON="${ATLAS_VENDOR_PYTHON:-$factory/env/lib/python3.12/site-packages}"
if [[ -z "$AUTOLIFE_SDK_ENVIRONMENT" && -f "$ATLAS_ROOT/data/machine/sdk_manifest_path" ]]; then
    read -r manifest < "$ATLAS_ROOT/data/machine/sdk_manifest_path"
    if [[ -f "$manifest" ]]; then export AUTOLIFE_SDK_ENVIRONMENT="$manifest"; fi
fi
export PATH="$workspace/runtime/bin:$PATH"
export NAVIGATION_ROOT="${ATLAS_NAVIGATION_ROOT:-$workspace/src/control_center_navigation}"
export V6_PLATFORM_ROOT="$workspace" V6_TOPIC_SUFFIX="0_$ROBOT_ID" AUTOLIFE_CAMERA_PROTOCOL=ALSHM001
export CMEEL_PREFIX="$workspace/venvs/openarmx_v4_placo/lib/python3.12/site-packages/cmeel.prefix"
export PYTHONPATH="$ATLAS_ROOT:$workspace:$workspace/src/autolife_robot_control_center:$workspace/deps/void-cog:$workspace/deps/autolife_s2_voice:$CMEEL_PREFIX/lib/python3.12/site-packages:$workspace/runtime/lib/python3.12/site-packages:${PYTHONPATH:-}"
export LD_LIBRARY_PATH="$workspace/native:$factory/lib:$CMEEL_PREFIX/lib:${LD_LIBRARY_PATH:-}"
export VR_NAVIGATION_ENTRY="$workspace/bin/vr_navigation_stack" AUTOLIFE_PERSISTENT_HANDOFF_UNITS=flow-service.service
export AUTOLIFE_TTS_CONFIG="$ATLAS_ROOT/assets/defaults/tts_matcha.yaml" ATLAS_TTS_MODELS="$ATLAS_ROOT/assets/models/task_tts/models"
export AUTOLIFE_ASR_MODELS_DIR="$workspace/deps/asr-models"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
