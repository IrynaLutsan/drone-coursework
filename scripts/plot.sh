#!/usr/bin/env bash
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
docker run --rm -v "$PROJECT_DIR:/workspace" drone-coursework:latest bash -c '
    for run in results/*/summary.json; do
        python3 -W ignore scripts/plot_mission.py "$(dirname "$run")"
    done
    python3 -W ignore scripts/plot_experiments.py'
