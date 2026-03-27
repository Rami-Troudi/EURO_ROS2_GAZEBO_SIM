#!/bin/bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/sim_common.sh"


show_help() {
    cat <<EOF
Eurobot simulation operator interface

Usage:
  $0 up [--rebuild-image]
  $0 down
  $0 status
  $0 shell
  $0 build [package...]
  $0 launch [blue_bt|yellow_bt|static_nav]
  $0 software-only [blue_bt|yellow_bt|static_nav]
  $0 exec -- <command...>

Recommended workflow:
  1. $0 up
  2. $0 shell
  3. In the shell: sim_build, sim_blue, sim_yellow, sim_static

Notes:
  - The sim container stays alive until you run '$0 down'.
  - The repo is mounted live at /work/repo inside the container.
  - Add or tweak ROS packages under src/, then rebuild only what changed.
EOF
}


launch_graphical() {
    local mode="$1"
    case "$mode" in
        blue_bt|yellow_bt|static_nav) ;;
        *) sim_die "Unsupported graphical mode: $mode" ;;
    esac
    sim_validate_ground_truth
    sim_start_container
    sim_build_packages
    sim_exec "ros2 launch simulation eurobot_graphical.launch.py mode:=$mode use_rviz:=true headless:=false"
}


launch_software_only() {
    local mode="$1"
    case "$mode" in
        blue_bt|yellow_bt|static_nav) ;;
        *) sim_die "Unsupported software-only mode: $mode" ;;
    esac
    sim_validate_ground_truth
    sim_start_container
    sim_build_packages
    sim_exec "ros2 launch simulation software_only.launch.py mode:=$mode"
}


main() {
    local cmd="${1:-help}"
    shift || true

    case "$cmd" in
        up)
            local rebuild="false"
            while [[ $# -gt 0 ]]; do
                case "$1" in
                    --rebuild-image) rebuild="true" ;;
                    *) sim_die "Unknown argument for up: $1" ;;
                esac
                shift
            done
            sim_require_podman
            sim_require_display
            sim_validate_ground_truth
            sim_ensure_image "$rebuild"
            sim_start_container
            echo "Simulation container is ready."
            echo "Open a ROS shell with: ./scripts/sim.sh shell"
            ;;
        down)
            sim_stop_container
            echo "Simulation container stopped."
            ;;
        status)
            sim_status
            ;;
        shell)
            sim_validate_ground_truth
            sim_ensure_image "false"
            sim_exec_tty
            ;;
        build)
            sim_validate_ground_truth
            sim_ensure_image "false"
            sim_build_packages "$@"
            ;;
        launch)
            launch_graphical "${1:-blue_bt}"
            ;;
        software-only)
            launch_software_only "${1:-blue_bt}"
            ;;
        exec)
            [[ "${1:-}" == "--" ]] || sim_die "Usage: $0 exec -- <command...>"
            shift
            [[ "$#" -gt 0 ]] || sim_die "Usage: $0 exec -- <command...>"
            sim_validate_ground_truth
            sim_ensure_image "false"
            sim_exec "$*"
            ;;
        help|-h|--help)
            show_help
            ;;
        *)
            sim_die "Unknown command: $cmd"
            ;;
    esac
}


main "$@"
