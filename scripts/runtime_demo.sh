#!/bin/bash
set -e
pids=()
cleanup() {
    trap - INT TERM EXIT
    for pid in "${pids[@]}"; do kill -INT "$pid" 2>/dev/null || true; done
    wait || true
}
trap cleanup INT TERM EXIT

run-headless ros2 launch webots_ros2_simulations blocks_world.launch.py &
pids+=("$!")
for agent in gripper_a carrier_a carrier_b carrier_c; do
    sleep 15
    ros2 launch ros2_bdi_on_webots "$agent.launch.py" &
    pids+=("$!")
done
wait -n "${pids[@]}"
