#!/bin/bash
# 依次在 RViz 中播放所有 9 个 OpenArmX 动作
# 用法: bash openarmx_ws/play_all_motions.sh [每个动作播放秒数, 默认8]

PLAY_SEC=${1:-8}
DATA_DIR="/home/arenalabs/Desktop/Gen2Humanoid/smpl_data_2_eric"
WS_DIR="/home/arenalabs/Desktop/Gen2Humanoid/openarmx_ws"

export PATH="/usr/bin:/usr/local/bin:$(echo $PATH | tr ':' '\n' | grep -v miniconda | grep -v conda | tr '\n' ':')"
source /opt/ros/humble/setup.bash
source "$WS_DIR/install/local_setup.bash" 2>/dev/null

MOTIONS=(
    clapping_hands
    fold_arms
    handshake
    meta_quest_recording
    pointing_forward
    put_object_down
    raise_both_hands
    reach_and_grab
    thumbs_up
)

echo "================================================"
echo "  OpenArmX 动作回放 (共 ${#MOTIONS[@]} 个)"
echo "  每个动作播放 ${PLAY_SEC} 秒"
echo "================================================"
echo ""

for i in "${!MOTIONS[@]}"; do
    NAME="${MOTIONS[$i]}"
    IDX=$((i + 1))
    PKL="$DATA_DIR/$NAME/openarmx_motion.pkl"

    if [ ! -f "$PKL" ]; then
        echo "[$IDX/${#MOTIONS[@]}] 跳过 $NAME (文件不存在)"
        continue
    fi

    echo "[$IDX/${#MOTIONS[@]}] 播放: $NAME"

    ros2 launch openarmx_shadow playback.launch.py \
        motion_file:="$PKL" \
        loop:=true \
        speed:=1.0 \
        start_delay:=2.0 \
        &>/tmp/playback_$NAME.log &
    LAUNCH_PID=$!

    sleep "$PLAY_SEC"

    # 清理本轮进程
    kill $LAUNCH_PID 2>/dev/null
    wait $LAUNCH_PID 2>/dev/null
    pkill -f rviz2 2>/dev/null
    pkill -f motion_player 2>/dev/null
    pkill -f robot_state_publisher 2>/dev/null
    sleep 1

    echo "    完成"
    echo ""
done

echo "================================================"
echo "  全部 ${#MOTIONS[@]} 个动作播放完毕"
echo "================================================"
