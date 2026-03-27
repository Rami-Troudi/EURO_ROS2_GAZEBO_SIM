#!/bin/bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MODE="blue_bt"
REBUILD_IMAGE="false"

show_help() {
    cat <<EOF
Eurobot 2026 graphical simulation launcher

Usage: $0 [--mode blue_bt|yellow_bt|static_nav] [--rebuild-image]

This launcher is the compatibility entrypoint.
For the full operator interface use:
  ./scripts/sim.sh help
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --mode)
            MODE="${2:-}"
            shift 2
            ;;
        --rebuild-image)
            REBUILD_IMAGE="true"
            shift
            ;;
        --help|-h)
            show_help
            exit 0
            ;;
        *)
            echo "Unknown argument: $1" >&2
            show_help
            exit 1
            ;;
    esac
done

case "$MODE" in
    blue_bt|yellow_bt|static_nav)
        ;;
    *)
        echo "Unsupported mode: $MODE" >&2
        exit 1
        ;;
esac

if [[ "$REBUILD_IMAGE" == "true" ]]; then
    "$SCRIPT_DIR/sim.sh" up --rebuild-image
    exec "$SCRIPT_DIR/sim.sh" launch "$MODE"
else
    exec "$SCRIPT_DIR/sim.sh" launch "$MODE"
fi
