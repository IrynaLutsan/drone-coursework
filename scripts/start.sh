#!/usr/bin/env bash
# usage: scripts/start.sh [ros2 launch arguments], e.g. use_gz_sim_gui:=false
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"

LOG_FILE="logs/sim_$(date +%Y%m%d_%H%M%S).log"
mkdir -p "$PROJECT_DIR/logs"

compose down --remove-orphans >/dev/null 2>&1 || true
compose up -d
# 2d lidar: lower beams of the 3d one hit the floor and spoil /scan
docker exec -d "$CONTAINER" bash -c "source scripts/ros_env.sh && mkdir -p .sitl && cd .sitl \
    && ros2 launch ardupilot_gz_bringup iris_maze.launch.py rviz:=false lidar_dim:=2 $* \
    > /workspace/$LOG_FILE 2>&1"
echo "Журнал симуляції: $LOG_FILE"

wait_for() {
    echo -n "$1"
    for _ in $(seq 1 120); do
        if in_container "$2" >/dev/null 2>&1; then echo " готово"; return 0; fi
        echo -n "."
        sleep 2
    done
    echo; echo "Не дочекалися, перевірте $LOG_FILE" >&2
    exit 1
}
wait_for "ArduPilot" "timeout 5 ros2 topic echo --once /ap/v1/status"
wait_for "EKF" "grep -q 'EKF3 IMU1 is using GPS' $LOG_FILE \
    && timeout 5 ros2 service call /ap/v1/prearm_check std_srvs/srv/Trigger | grep -q 'success=True'"
echo "Вікно Gazebo: $GUI_URL"
