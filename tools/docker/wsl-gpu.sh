#!/usr/bin/env bash

# ============================================================
# AUTORACE 2026
# Docker launcher
#
# Modes:
#   mode:=simulation - WSL2, Gazebo, PyTorch
#   mode:=robot      - Orange Pi, RKNN, no Gazebo
# ============================================================

set -Eeuo pipefail

# ------------------------------------------------------------
# 0. Select execution mode
# ------------------------------------------------------------

MODE="simulation"
ROS_ARGS=()

for arg in "$@"; do
    if [[ "$arg" == mode:=* ]]; then
        REQUESTED_MODE="${arg#mode:=}"

        case "$REQUESTED_MODE" in
            simulation|robot)
                MODE="$REQUESTED_MODE"
                ;;
            *)
                echo "[ERROR] Unknown mode: $REQUESTED_MODE"
                echo "[ERROR] Allowed modes: simulation, robot"
                exit 1
                ;;
        esac
    else
        ROS_ARGS+=("$arg")
    fi
done

# Remove mode:=... from arguments passed to ROS 2.
set -- "${ROS_ARGS[@]}"

# ------------------------------------------------------------
# 1. Project configuration
# ------------------------------------------------------------

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "$SCRIPT_DIR/../.." && pwd)"

case "$MODE" in
    simulation)
        IMAGE="${ROS_IMAGE:-autorace-vision:local}"
        CONTAINER_NAME="${SIM_NAME:-autorace-sim}"
        ;;
    robot)
        IMAGE="${ROS_IMAGE:-autorace-robot:local}"
        CONTAINER_NAME="${SIM_NAME:-autorace-robot}"
        ;;
esac

GPU_MODE="${GPU_MODE:-auto}"

WORKSPACE="/ws"

case "$MODE" in
    simulation)
        BUILD_DIR=".docker/colcon/build"
        INSTALL_DIR=".docker/colcon/install"
        LOG_DIR=".docker/colcon/log"
        ;;
    robot)
        BUILD_DIR=".docker/colcon/robot-build"
        INSTALL_DIR=".docker/colcon/robot-install"
        LOG_DIR=".docker/colcon/robot-log"
        ;;
esac

DOCKER_ARGS=()

# ------------------------------------------------------------
# 2. Logging
# ------------------------------------------------------------

log() {
    echo "[INFO] $*"
}

warn() {
    echo "[WARN] $*" >&2
}

error() {
    echo "[ERROR] $*" >&2
}

# ------------------------------------------------------------
# 3. Startup information
# ------------------------------------------------------------

echo ""
echo "============================================================"
echo " AUTORACE 2026 - DOCKER LAUNCHER"
echo "============================================================"

log "Repository: $REPO_DIR"
log "Execution mode: $MODE"
log "Docker image: $IMAGE"
log "Container: $CONTAINER_NAME"
log "Workspace: $WORKSPACE"
log "GPU mode: $GPU_MODE"
log "Architecture: $(uname -m)"

echo "============================================================"

# ------------------------------------------------------------
# 4. Check Docker
# ------------------------------------------------------------

if ! command -v docker >/dev/null 2>&1; then
    error "Docker is not installed."
    exit 1
fi

if ! docker info >/dev/null 2>&1; then
    error "Docker daemon is not running."
    exit 1
fi

log "Docker daemon is available."

# ------------------------------------------------------------
# 5-6. Simulation graphics and NVIDIA configuration
# ------------------------------------------------------------

if [[ "$MODE" == "simulation" ]]; then

    echo ""
    echo "========== GRAPHICS CONFIGURATION =========="

    log "DISPLAY: ${DISPLAY:-not configured}"

    if [[ -e /dev/dxg ]]; then
        log "/dev/dxg: available"

        DOCKER_ARGS+=(--device /dev/dxg)

        if [[ -d /usr/lib/wsl ]]; then
            DOCKER_ARGS+=(-v /usr/lib/wsl:/usr/lib/wsl:ro)
            log "WSL graphics libraries: available"
        else
            warn "/usr/lib/wsl not found."
        fi

        if [[ -d /usr/lib/wsl/lib ]]; then
            DOCKER_ARGS+=(-e LIBGL_ALWAYS_SOFTWARE=1)
            DOCKER_ARGS+=(-e GALLIUM_DRIVER=llvmpipe)
            log "Mesa llvmpipe software rendering enabled."
        fi
    else
        warn "/dev/dxg not found. GPU acceleration unavailable."
        log "Container will use available CPU/software rendering."
    fi

    if [[ -d /dev/dri ]]; then
        log "/dev/dri: available"

        if [[ -e /dev/dri/card0 ]]; then
            DOCKER_ARGS+=(--device /dev/dri/card0)
        fi

        if [[ -e /dev/dri/renderD128 ]]; then
            DOCKER_ARGS+=(--device /dev/dri/renderD128)
        fi
    else
        warn "/dev/dri not found. Continuing without DRM devices."
    fi

    if [[ -n "${MESA_D3D12_DEFAULT_ADAPTER_NAME:-}" ]]; then
        DOCKER_ARGS+=(
            -e "MESA_D3D12_DEFAULT_ADAPTER_NAME=$MESA_D3D12_DEFAULT_ADAPTER_NAME"
        )
        log "Graphics adapter override: $MESA_D3D12_DEFAULT_ADAPTER_NAME"
    fi

    case "$GPU_MODE" in
        auto|cpu)
            log "NVIDIA Docker GPU access is disabled."
            ;;

        nvidia)
            if ! docker info --format '{{json .Runtimes}}' | grep -q nvidia; then
                error "NVIDIA Docker runtime was not detected."
                error "Check NVIDIA Container Toolkit installation."
                exit 1
            fi

            DOCKER_ARGS+=(--gpus all)
            log "NVIDIA GPU access enabled."
            ;;

        *)
            error "Unknown GPU_MODE: $GPU_MODE"
            error "Allowed values: auto, cpu, nvidia"
            exit 1
            ;;
    esac

else
    log "Robot mode: skipping WSLg and NVIDIA configuration."
fi

# ------------------------------------------------------------
# 7. Check image
# ------------------------------------------------------------

if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
    error "Docker image '$IMAGE' not found."
    echo ""

    if [[ "$MODE" == "simulation" ]]; then
        echo "Build the simulation image:"
        echo "docker build -f Dockerfile.vision -t autorace-vision:local ."
    else
        echo "Robot Docker image has not been built yet."
        echo "Expected image: $IMAGE"
    fi

    exit 1
fi

log "Docker image found."

# ------------------------------------------------------------
# 8. Check workspace
# ------------------------------------------------------------

for directory in "$BUILD_DIR" "$INSTALL_DIR" "$LOG_DIR"; do
    mkdir -p "$REPO_DIR/$directory"
done

log "Persistent workspace directories prepared."

# ------------------------------------------------------------
# 9. Configure WSLg
# ------------------------------------------------------------

if [[ "$MODE" == "simulation" ]]; then

    if [[ -n "${DISPLAY:-}" ]]; then
        DOCKER_ARGS+=(-e "DISPLAY=$DISPLAY")
    fi

    if [[ -n "${WAYLAND_DISPLAY:-}" ]]; then
        DOCKER_ARGS+=(-e "WAYLAND_DISPLAY=$WAYLAND_DISPLAY")
    fi

    if [[ -n "${XDG_RUNTIME_DIR:-}" ]]; then
        DOCKER_ARGS+=(-e "XDG_RUNTIME_DIR=$XDG_RUNTIME_DIR")
    fi

    if [[ -n "${PULSE_SERVER:-}" ]]; then
        DOCKER_ARGS+=(-e "PULSE_SERVER=$PULSE_SERVER")
    fi

    if [[ -d /tmp/.X11-unix ]]; then
        DOCKER_ARGS+=(-v /tmp/.X11-unix:/tmp/.X11-unix:ro)
    fi

    if [[ -d /mnt/wslg ]]; then
        DOCKER_ARGS+=(-v /mnt/wslg:/mnt/wslg:ro)
    fi

fi

# ------------------------------------------------------------
# 10. ROS 2 configuration
# ------------------------------------------------------------

DOCKER_ARGS+=(
    -e "AUTORACE_MODE=$MODE"
    -e "BUILD_DIR=$BUILD_DIR"
    -e "INSTALL_DIR=$INSTALL_DIR"
    -e "LOG_DIR=$LOG_DIR"
    -e OPENBLAS_NUM_THREADS=1
)

if [[ "$MODE" == "simulation" ]]; then
    DOCKER_ARGS+=(
        -e FASTDDS_DEFAULT_PROFILES_FILE=/ws/tools/docker/fastdds.xml
        -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
        -e GZ_IP=127.0.0.1
    )
fi

# ------------------------------------------------------------
# 11. Start container
# ------------------------------------------------------------

echo ""
echo "============================================================"
echo " STARTING DOCKER CONTAINER"
echo "============================================================"

log "Image: $IMAGE"
log "Container: $CONTAINER_NAME"
log "Execution mode: $MODE"
log "GPU mode: $GPU_MODE"
log "Starting ROS 2 workspace..."

if [[ "$MODE" == "simulation" ]]; then
    NETWORK_MODE="none"
else
    NETWORK_MODE="host"
fi

log "Docker network mode: $NETWORK_MODE"

if docker run --rm --init \
    --name "$CONTAINER_NAME" \
    --network "$NETWORK_MODE" \
    --shm-size 1g \
    "${DOCKER_ARGS[@]}" \
    -v "$REPO_DIR/src:/ws/src:ro" \
    -v "$REPO_DIR/models:/ws/models:ro" \
    -v "$REPO_DIR/tools:/ws/tools:ro" \
    -v "$REPO_DIR/$BUILD_DIR:/ws/$BUILD_DIR:rw" \
    -v "$REPO_DIR/$INSTALL_DIR:/ws/$INSTALL_DIR:rw" \
    -v "$REPO_DIR/$LOG_DIR:/ws/$LOG_DIR:rw" \
    -w "$WORKSPACE" \
    --entrypoint /bin/bash \
    "$IMAGE" -ec '

        echo ""
        echo "============================================================"
        echo " ROS 2 ENVIRONMENT"
        echo "============================================================"

        if [[ "$AUTORACE_MODE" == "simulation" ]]; then
            source /opt/ros/lyrical/setup.bash
        else
            source /opt/ros/humble/setup.bash
        fi

        echo "[INFO] AUTORACE_MODE=$AUTORACE_MODE"
        echo "[INFO] ROS_DISTRO=$ROS_DISTRO"
        echo "[INFO] Python: $(python3 --version)"
        echo "[INFO] Workspace: $PWD"

        # ----------------------------------------------------
        # 12. Build ROS 2 workspace
        # ----------------------------------------------------

        echo ""
        echo "============================================================"
        echo " BUILDING ROS 2 PACKAGES"
        echo "============================================================"

        if [[ "$AUTORACE_MODE" == "simulation" ]]; then
            colcon \
                --log-base "$LOG_DIR" \
                build \
                --symlink-install \
                --packages-up-to \
                    robocar_lane \
                    lidar_perception \
                    motion_control \
                    mission_handlers \
                    object_detection \
                --build-base "$BUILD_DIR" \
                --install-base "$INSTALL_DIR"
        else
            colcon \
                --log-base "$LOG_DIR" \
                build \
                --base-paths /ws/src \
                --build-base "$BUILD_DIR" \
                --install-base "$INSTALL_DIR" \
                --packages-select \
                    lane_vision \
                    lidar_perception \
                    motion_control \
                    mission_handlers \
                    object_detection \
                    robocar_lane
        fi

        echo ""
        echo "[INFO] Build completed successfully."

        # ----------------------------------------------------
        # 13. Source workspace
        # ----------------------------------------------------

        echo ""
        echo "[INFO] Loading workspace..."

        source "$INSTALL_DIR/setup.bash"

        echo "[INFO] Workspace loaded successfully."

        # ----------------------------------------------------
        # 14. Start ROS 2 launch
        # ----------------------------------------------------

        echo ""
        echo "============================================================"
        echo " STARTING AUTORACE"
        echo "============================================================"

        echo "[INFO] Package: robocar_lane"
        echo "[INFO] Launch file: robocar_lane.launch.py"

        if [[ "$AUTORACE_MODE" == "simulation" ]]; then
            exec ros2 launch \
                robocar_lane \
                robocar_lane.launch.py \
                "$@"
        else
            exec ros2 launch \
                robocar_lane \
                robocar_lane.launch.py \
                start_sim:=false \
                use_sim_time:=false \
                detector_profile:=robot \
                drive:=true \
                "$@"
        fi

    ' autorace "$@"
then
    EXIT_CODE=0
else
    EXIT_CODE=$?
fi

# ------------------------------------------------------------
# 15. Exit information
# ------------------------------------------------------------

echo ""
echo "============================================================"

if [[ $EXIT_CODE -eq 0 ]]; then
    log "Container stopped successfully."
else
    error "Container exited with code $EXIT_CODE."
fi

echo "============================================================"

exit "$EXIT_CODE"
