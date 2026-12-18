#!/usr/bin/env bash
# usage: scripts/experiments.sh [speed_0.3 speed_0.5 speed_0.7 static dynamic full]
set -uo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"

# keep macos awake during the series
command -v caffeinate >/dev/null && caffeinate -i -w $$ &

RUNS=("$@")
[ ${#RUNS[@]} -gt 0 ] || RUNS=(speed_0.3 speed_0.5 speed_0.7 static dynamic full)
failed=0
for run in "${RUNS[@]}"; do
    case "$run" in
        speed_*) scenario=base; speed="${run#speed_}"; extra=("max_speed:=${speed%%_*}") ;;
        *) scenario="${run%%_*}"; extra=() ;;
    esac
    echo "=== $run"
    if "$PROJECT_DIR/scripts/start.sh" >/dev/null \
        && "$PROJECT_DIR/scripts/run_mission.sh" "$scenario" "$run" ${extra[@]+"${extra[@]}"} >/dev/null; then
        echo "успішно"
    else
        echo "НЕВДАЧА, журнал logs/mission_$run.log"; failed=1
    fi
done
exit $failed
