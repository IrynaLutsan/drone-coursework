#!/usr/bin/env bash
# settings shared by all scripts
PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CONTAINER=drone_coursework
BASE_IMAGE=fpv-lab2:humble-harmonic-mac
GUI_URL="http://localhost:6080/vnc.html?autoconnect=1&resize=remote"

compose() { docker compose -f "$PROJECT_DIR/docker-compose.yml" "$@"; }

ensure_container() {
    docker ps --format '{{.Names}}' | grep -qx "$CONTAINER" || compose up -d
}

in_container() { docker exec "$CONTAINER" bash -c "source scripts/ros_env.sh && $*"; }

build_ws() {
    in_container "cd ros2_ws && colcon build --symlink-install --packages-select drone_mission" >/dev/null
}
