#!/bin/bash
# Play all FK-fixed motions sequentially

MOTIONS_DIR="$(dirname "$0")/motions"
DURATION=6  # seconds per motion

# List of motions (excluding meta_quest_recording)
MOTIONS=(
    "clapping_hands"
    "fold_arms"
    "handshake"
    "pointing_forward"
    "put_object_down"
    "raise_both_hands"
    "reach_and_grab"
    "thumbs_up"
)

source /opt/ros/humble/setup.bash
source "$(dirname "$0")/install/local_setup.bash" 2>/dev/null

for motion in "${MOTIONS[@]}"; do
    PKL="${MOTIONS_DIR}/${motion}_fk_fixed.pkl"
    if [[ ! -f "$PKL" ]]; then
        echo "Skipping $motion (file not found)"
        continue
    fi
    
    echo ""
    echo "=========================================="
    echo "Playing: $motion"
    echo "=========================================="
    
    timeout $DURATION ros2 launch openarmx_shadow playback.launch.py \
        motion_file:="$PKL" \
        loop:=true \
        speed:=1.0 \
        start_delay:=1.0
    
    # Clean up between motions
    pkill -9 -f motion_player_node 2>/dev/null
    pkill -9 -f robot_state_publisher 2>/dev/null
    pkill -9 -f rviz2 2>/dev/null
    sleep 1
done

echo ""
echo "All motions played!"
