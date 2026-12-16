#!/usr/bin/env bash
# 单进程只构建一个 Isaac 世界。多个种子依次使用独立进程。
set -eo pipefail
ulimit -c 0
scripts=$(cd "$(dirname "$0")" && pwd -P)
root=$(cd "$scripts/../.." && pwd -P)
mode=${1:-help}
if [[ $# -gt 0 ]]; then shift; fi
case "$mode" in
    prepare) exec python3 -B "$scripts/prepare_beam_v270.py" ;;
    report) exec python3 -B "$scripts/beam_v270.py" report "$@" ;;
    check|smoke|run) ;;
    *) echo '用法  bash roboassemblybench/scripts/run_beam_v270.sh prepare|check|smoke|run|report [布局种子 ...]' >&2
       exit 2 ;;
esac
if [[ ! -f "${ISAAC_SIM_ROOT:-}/setup_conda_env.sh" ]]; then
    echo '请设置 ISAAC_SIM_ROOT，指向解压后的 Isaac Sim 5.1.0 目录。' >&2
    exit 2
fi
if [[ "${OMNI_KIT_ACCEPT_EULA:-}" != YES && "$mode" != check ]]; then
    echo '请先阅读并同意 Isaac Sim 许可条款，再设置 OMNI_KIT_ACCEPT_EULA=YES。' >&2
    exit 2
fi
python -B "$scripts/prepare_beam_v270.py"
base="$root/outputs/beam_v270"
runtime="$base/runtime"
export ISAAC_SIM_ROOT=$(cd "$ISAAC_SIM_ROOT" && pwd -P)
python_bin=$(command -v python)
export BEAM_FFMPEG="${BEAM_FFMPEG:-$(command -v ffmpeg || true)}"
if [[ ! -x "$BEAM_FFMPEG" ]] || ! "$BEAM_FFMPEG" -hide_banner -encoders 2>/dev/null | grep -w libx264 >/dev/null; then
    echo '请设置 BEAM_FFMPEG，指向带 libx264 的 ffmpeg 可执行文件。' >&2
    exit 2
fi
cd "$runtime/source"
# 防止旧实验留下的 BEAM_* 开关覆盖本版本的行为。
for var in ${!BEAM_@}; do
    if [[ $var != BEAM_FFMPEG ]]; then unset "$var"; fi
done
source "$ISAAC_SIM_ROOT/setup_conda_env.sh"
export PYTHONPATH="$runtime/source:${PYTHONPATH:-}:$ISAAC_SIM_ROOT/exts/isaacsim.robot_motion.lula/pip_prebundle"
export INTERNUTOPIA_ASSETS_PATH="$runtime/source/internutopia/assets"
export ISAAC_ASSETS_ROOT="${ISAAC_ASSETS_ROOT:-https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/5.1}"
if [[ -z "${VK_ICD_FILENAMES:-}" && -f /usr/share/vulkan/icd.d/nvidia_icd.json ]]; then
    export VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/nvidia_icd.json
fi
# check 只构建配置，不创建仿真环境或输出文件。
configure() {
    export BEAM_PHYSICAL_ACCEPTANCE_PROFILE=plumbers_staged_v2
    export BEAM_COMMON_POSE_WINDOW=1 BEAM_FINAL_POSE_ACCEPTANCE=1
    export BEAM_FINAL_POSE_TRACE_PATH="$OUT/final_pose_window_trace.jsonl"
    export BEAM_STREAMING_CAPTURE=1
    export BEAM_POST_FAILURE_VIDEO_SECONDS=5
    export BEAM_EXPLORE_CONTINUE=0
    export BEAM_GRIPPER_SHELL_VISUALS=1
    export BEAM_COLUMN3_SIDE_CLEARANCE_ROUTE=1
    export BEAM_EMPTY_RETREAT_LOCAL_IK=1 BEAM_COLUMN2_SIDE_CLEARANCE_ROUTE=1
    export BEAM_COLUMN3_TRANSPORT_RAISE_M=0.16
    export BEAM_COLUMN3_CARRY_PEAK_FORCE_BAND_N=16,24
    export INTERNUTOPIA_EXTENSION_PROFILE=ur5e_assembly
    export PYTHONUNBUFFERED=1 PYTHONNOUSERSITE=1
    export OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 ISAACSIM_THREAD_COUNT=4
    export BEAM_COLUMN3_PICKUP_DEPTH_M=-0.004
    export BEAM_COLUMN3_TURN_ANGULAR_SPEED_RAD_S=0.20
    export BEAM_COLUMN3_TURN_PEAK_FORCE_BAND_N=16,24
    export BEAM_PHYSICS_SOLVER_TYPE=TGS
    export BEAM_EXTERNAL_FORCES_EVERY_ITERATION=0
    export BEAM_IDLE_HOLD_ANCHOR=1
    export BEAM_LOADED_TARGET_HOLD_SECONDS=0
    export BEAM_EXPLORE_POST_SEAT=0
    export BEAM_CAP0_PICKUP_DEPTH_M=-0.0015
    export BEAM_PART0_WINDOW_SPEEDUP=1
    export BEAM_FAST_MOTION=1 BEAM_FINAL_ASSEMBLY_LOAD=1
    export BEAM_PART0_RELEASE_AFTER_CLEAR=1
    export BEAM_RELEASE_WITHOUT_STACK_WINDOW=1
    export BEAM_HANDOVER_UNLOAD_LIFT=1
    export BEAM_HANDOVER_UNLOAD_LIFT_M=0.0002
    export BEAM_LAYOUT_RELATIVE_JOINTS=1
    export BEAM_JOINT_MOVE_HARD_LIMIT_UNWRAP=1
    export BEAM_EMPTY_WRIST_UNWIND=1
    export BEAM_LOADED_ASYMMETRIC_HOLD=1
    export BEAM_PART3_INSERT_ORIENTATION=0
    export BEAM_PART3_PEEL_CARRY_BAND=1
    export BEAM_RECENTER_TRANSLATION_ONLY_ALL=1
    export BEAM_TERMINAL_VERTICAL_LIFT_M=0.08 BEAM_LAYOUT_ROBUST=1
    export BEAM_AB_OUT="$OUT"
    export BEAM_OPT_PROBE_TRACE=1 BEAM_OPT_FASTCOPY=1 BEAM_OPT_FRAME_CACHE=1 BEAM_OPT_VELOCITY_CACHE=1
    export BEAM_OPT_FULL_TRACE_FROM_STEP=45000 BEAM_OPT_FULL_TRACE_STRIDE=128
    export BEAM_CONTACT_TRACE_PATH="$OUT/contact_trace.jsonl"
    export BEAM_SUPPORT_CONTACT_TRACE=1
    export BEAM_ENTITY_GEOMETRY_CHECK=1
    export BEAM_ENTITY_GEOMETRY_TRACE_PATH=/dev/null
    unset BEAM_HOLD_TRACE_PATH
    unset BEAM_MOTION_TRACE_PATH
    unset BEAM_CLOSE_CONTROL_TRACE_PATH
    unset BEAM_CLOSE_GATE_TRACE_PATH
    unset BEAM_RELEASE_JOINT_TRACE_PATH
    unset BEAM_RECENTER_LIFECYCLE_TRACE_PATH
    unset BEAM_IDLE_HOLD_TRACE_PATH
    unset BEAM_EXPLORATION_TRACE_PATH
    unset DUAL_FRANKA_ATTACH_DEBUG_PATH
    export BEAM_PHYSICS_DIAGNOSTICS_UNFILTERED=1
    export BEAM_PHYSICS_DIAGNOSTICS=1
    export BEAM_PHYSICS_DIAGNOSTICS_PATH="$OUT/physics_boundary_trace.jsonl"
    export BEAM_PHYSICS_DIAGNOSTICS_STRIDE=128
    export BEAM_PHYSICS_DIAGNOSTICS_OBJECTS=fabrica_beam_6,fabrica_beam_3,fabrica_beam_2,fabrica_beam_1,fabrica_beam_0
    export BEAM_PHYSICS_DIAGNOSTICS_PHASES='*'
    export BEAM_PHYSICS_DIAGNOSTICS_START_STEP=45000 BEAM_PHYSICS_DIAGNOSTICS_END_STEP=-1
}

if [[ "$mode" == check ]]; then
    OUT="$base"
    configure
    exec "$python_bin" -B "$scripts/beam_v270.py" check "$@"
fi
if [[ $# -eq 0 ]]; then set -- 274231939; fi
for seed in "$@"; do
    if [[ ! "$seed" =~ ^(0|[1-9][0-9]*)$ ]]; then
        echo "布局种子必须是非负十进制整数  $seed" >&2
        exit 2
    fi
    OUT="$base/$mode/$seed"
    mkdir -p "$base/$mode"
    if ! mkdir "$OUT"; then
        echo "无法新建 $OUT ，如已运行过请先移走对应目录，或用 report 查看结果。" >&2
        exit 1
    fi
    configure
    # 420 步是计划中的短测终点，只有完整运行意外终止才额外录制 5 秒。
    if [[ "$mode" == smoke ]]; then export BEAM_POST_FAILURE_VIDEO_SECONDS=0; fi
    echo "Beam v270  $mode  $seed  $OUT"
    "$python_bin" -B -u "$scripts/beam_v270.py" "$mode" "$seed" \
        --worker-mode collect \
        --worker-recipe fabrica_beam_ur5e_staged \
        --worker-scene-profile taoyuan_grscenes_tabletop \
        --worker-results-path "$OUT/collect_results.json" \
        --worker-seeds 0 --worker-layout-seeds "$seed" \
        --max-trials 1 --start-seed 0 \
        --record-live-video --live-video-frame-stride 24 --live-video-fps 10 \
        --output-dir "$OUT" --domain-randomization --skip-episode-steps \
        --runtime-constraint-monitor --constraint-check-stride 8 \
        --assembly-sequence-precheck --stage-trajectory-precheck \
        --stage-precheck-stride 64 --stage-precheck-waypoints 4 --headless
    "$python_bin" -B "$scripts/beam_v270.py" "report-$mode" "$seed"
done
