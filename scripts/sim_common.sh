#!/bin/bash

set -euo pipefail

SIM_SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SIM_REPO_DIR="$(cd "$SIM_SCRIPT_DIR/.." && pwd)"
SIM_IMAGE_NAME="euro_ros2_humble_fortress:local"
SIM_CONTAINER_NAME="euro_ros2_sim"
SIM_DOCKERFILE="$SIM_REPO_DIR/docker/Dockerfile.humble-fortress"
SIM_DEFAULT_PACKAGES=(
    ros_custom_messages
    ros_can_interface
    jack_signal
    lidar_scripts
    mecanisme
    vision_color_mapper
    eurobot2026_bt
    simulation
    eurobot_description
    eurobot_gazebo
)


if command -v docker >/dev/null 2>&1 && docker info >/dev/null 2>&1; then
    CONTAINER_CLI="docker"
elif command -v podman >/dev/null 2>&1 && podman info >/dev/null 2>&1; then
    CONTAINER_CLI="podman"
elif command -v docker >/dev/null 2>&1; then
    CONTAINER_CLI="docker"
else
    CONTAINER_CLI="podman"
fi


sim_die() {
    echo "$*" >&2
    exit 1
}


sim_require_engine() {
    command -v "$CONTAINER_CLI" >/dev/null 2>&1 || sim_die "Container engine ($CONTAINER_CLI) is required."
}

sim_require_podman() {
    sim_require_engine
}


sim_require_display() {
    [[ -n "${DISPLAY:-}" ]] || sim_die "DISPLAY is not set. A desktop session is required for the graphical sim."
    [[ -S "/tmp/.X11-unix/X${DISPLAY#:}" || -d /tmp/.X11-unix ]] || sim_die "X11 socket directory /tmp/.X11-unix is unavailable."
}


sim_resolve_xauth() {
    local xauth_source
    xauth_source="${XAUTHORITY:-/run/user/$(id -u)/gdm/Xauthority}"
    [[ -f "$xauth_source" ]] || sim_die "Xauthority file not found: $xauth_source"
    printf '%s\n' "$xauth_source"
}


sim_validate_ground_truth() {
    python3 "$SIM_REPO_DIR/scripts/validate_sim_ground_truth.py"
}


sim_container_exists() {
    "$CONTAINER_CLI" container inspect "$SIM_CONTAINER_NAME" >/dev/null 2>&1
}


sim_container_running() {
    [[ "$("$CONTAINER_CLI" inspect -f '{{.State.Running}}' "$SIM_CONTAINER_NAME" 2>/dev/null || true)" == "true" ]]
}


sim_ensure_image() {
    local rebuild="${1:-false}"
    if [[ "$rebuild" == "true" ]] || ! "$CONTAINER_CLI" image inspect "$SIM_IMAGE_NAME" >/dev/null 2>&1; then
        "$CONTAINER_CLI" build -t "$SIM_IMAGE_NAME" -f "$SIM_DOCKERFILE" "$SIM_REPO_DIR"
    fi
}


sim_start_container() {
    sim_require_engine
    sim_require_display

    if sim_container_running; then
        return 0
    fi

    if sim_container_exists; then
        if "$CONTAINER_CLI" start "$SIM_CONTAINER_NAME" >/dev/null 2>&1; then
            return 0
        fi
        "$CONTAINER_CLI" rm -f "$SIM_CONTAINER_NAME" >/dev/null 2>&1 || true
        local attempts=0
        while sim_container_exists; do
            attempts=$((attempts + 1))
            if [[ "$attempts" -ge 20 ]]; then
                sim_die "Timed out waiting for $SIM_CONTAINER_NAME to be removed."
            fi
            sleep 0.5
        done
    fi

    local xauth_source
    xauth_source="$(sim_resolve_xauth)"

    local -a device_args=()
    local device
    for device in /dev/dri/renderD128 /dev/dri/card1 /dev/dri/card0; do
        if [[ -e "$device" ]]; then
            device_args+=(--device "$device:$device")
        fi
    done

    "$CONTAINER_CLI" run -d \
        --name "$SIM_CONTAINER_NAME" \
        --hostname eurobot \
        --ipc=host \
        --net=host \
        -e DISPLAY="$DISPLAY" \
        -e QT_X11_NO_MITSHM=1 \
        -e XDG_RUNTIME_DIR=/tmp/runtime \
        -e MESA_GL_VERSION_OVERRIDE=3.3 \
        -e DRI_PRIME="${DRI_PRIME:-0}" \
        -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
        -v "$xauth_source:/root/.Xauthority:ro" \
        -v "$SIM_REPO_DIR:/work/repo:rw" \
        "${device_args[@]}" \
        "$SIM_IMAGE_NAME" \
        sleep infinity >/dev/null
}


sim_stop_container() {
    sim_require_engine
    if sim_container_exists; then
        "$CONTAINER_CLI" rm -f "$SIM_CONTAINER_NAME" >/dev/null
        local attempts=0
        while sim_container_exists; do
            attempts=$((attempts + 1))
            if [[ "$attempts" -ge 20 ]]; then
                sim_die "Timed out waiting for $SIM_CONTAINER_NAME to stop."
            fi
            sleep 0.5
        done
    fi
}


sim_exec() {
    sim_require_engine
    sim_start_container
    local command="$1"
    "$CONTAINER_CLI" exec "$SIM_CONTAINER_NAME" bash -lc "
        set -e
        mkdir -p /tmp/runtime
        chmod 700 /tmp/runtime
        cd /work/repo
        source /opt/ros/humble/setup.bash
        if [[ -f /work/repo/install/setup.bash ]]; then
            source /work/repo/install/setup.bash
        fi
        $command
    "
}


sim_exec_tty() {
    sim_require_engine
    sim_start_container
    "$CONTAINER_CLI" exec -it "$SIM_CONTAINER_NAME" bash --rcfile /work/repo/scripts/container_ros_rc.sh -i
}


sim_build_packages() {
    local packages=("$@")
    if [[ "${#packages[@]}" -eq 0 ]]; then
        packages=("${SIM_DEFAULT_PACKAGES[@]}")
    fi
    sim_exec "colcon build --base-paths src --symlink-install --packages-select ${packages[*]}"
}


sim_status() {
    sim_require_engine
    echo "engine: $CONTAINER_CLI"
    echo "repo: $SIM_REPO_DIR"
    echo "image: $SIM_IMAGE_NAME"
    echo "container: $SIM_CONTAINER_NAME"
    if "$CONTAINER_CLI" image inspect "$SIM_IMAGE_NAME" >/dev/null 2>&1; then
        echo "image_state: ready"
    else
        echo "image_state: missing"
    fi
    if sim_container_running; then
        echo "container_state: running"
    elif sim_container_exists; then
        echo "container_state: stopped"
    else
        echo "container_state: absent"
    fi
}
