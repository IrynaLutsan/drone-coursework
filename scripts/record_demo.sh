#!/usr/bin/env bash
# usage: scripts/record_demo.sh [scenario] [label] [launch arguments], video goes to video/
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"

SCENARIO="${1:-base}"
LABEL="${2:-demo_$SCENARIO}"
shift $(( $# > 2 ? 2 : $# ))
TERMINAL_LOG="logs/terminal_$LABEL.log"
mkdir -p "$PROJECT_DIR/video" "$PROJECT_DIR/logs"
cd "$PROJECT_DIR"
command -v caffeinate >/dev/null && caffeinate -i -w $$ &

echo '$ scripts/start.sh' > "$TERMINAL_LOG"
scripts/start.sh use_gz_sim_gui:=false >> "$TERMINAL_LOG" 2>&1

# a separate display: an open novnc tab resizes the main one
show() { docker exec -d -e DISPLAY=:2 "$CONTAINER" bash -c "source scripts/ros_env.sh && $*"; }
in_container "python3 scripts/demo/place_windows.py"
show "Xvnc :2 -geometry 1920x1080 -depth 24 -SecurityTypes None -localhost"
sleep 3
show "openbox"
# docker caches files written on the host, so the log is streamed into the container
tail -n +1 -F "$TERMINAL_LOG" | docker exec -i "$CONTAINER" bash -c 'cat > /tmp/terminal.log' &
trap 'pkill -P $$ || true' EXIT
show "xterm -fa 'DejaVu Sans Mono' -fs 11 -bg '#1e1e1e' -fg '#e6e6e6' -geometry 210x19+0+690 \
    -T Terminal -e \"tail -n +1 -F /tmp/terminal.log | sed -u -E 's/^\[([a-z_]+)-[0-9]+\] \[[A-Z]+\] \[[0-9.]+\] \[[a-z_]+\]: /\1: /'\""
show "gz sim -g --gui-config scripts/demo/gazebo.config > logs/gazebo_gui.log 2>&1"
show "rviz2 -d ros2_ws/src/drone_mission/config/mission.rviz --ros-args -p use_sim_time:=true > logs/rviz.log 2>&1"
sleep 25
show "python3 scripts/demo/record_screen.py video/$LABEL.mp4 > logs/recorder.log 2>&1"
sleep 5
echo "\$ scripts/run_mission.sh $SCENARIO $LABEL $*" >> "$TERMINAL_LOG"
status=0
scripts/run_mission.sh "$SCENARIO" "$LABEL" "$@" >> "$TERMINAL_LOG" 2>&1 || status=$?
sleep 5
docker exec "$CONTAINER" pkill -INT -f record_screen.py || true
while docker exec "$CONTAINER" pgrep -f record_screen.py >/dev/null; do sleep 1; done
cat logs/recorder.log
exit $status
