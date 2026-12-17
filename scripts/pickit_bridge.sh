#!/usr/bin/env bash
# ==============================================================================
# Pickit Isaac Sim Interface - Bridge Lifecycle Manager
# ==============================================================================
# Manages the Pickit camera bridge stack (ros2_pcd_publisher & zenoh-bridge)
# for NVIDIA Isaac Sim integration.
#
# Usage:
#   ./scripts/pickit_bridge.sh [--build|--start|--stop|--restart|--clean-build|--status|--logs|--set-quality|--param-set|--param-get]
# ==============================================================================

set -Eeuo pipefail

# Color formatting
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
CYAN='\033[0;36m'
NC='\033[0m' # No Color

# Determine script location
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

# Discover Pickit integration repository location
find_pickit_repo() {
    local candidates=(
        "${PICKIT_REPO_DIR:-}"
        "${REPO_ROOT}"
        "${SCRIPT_DIR}"
        "${REPO_ROOT}/external/Pickit-Isaac-Sim-integration"
    )

    for dir in "${candidates[@]}"; do
        if [[ -n "${dir}" && -d "${dir}" && -f "${dir}/compose.yaml" ]]; then
            (cd "${dir}" && pwd)
            return 0
        fi
    done

    # Default to parent of scripts/
    echo "${REPO_ROOT}"
}

PICKIT_REPO_DIR="$(find_pickit_repo)"
PCD_WS_DIR="${PICKIT_REPO_DIR}/docker/pcd_converter/mounted_folder/pcd_converter_ws"
ENV_FILE="${PICKIT_REPO_DIR}/.env"
ENV_EXAMPLE="${PICKIT_REPO_DIR}/.env.example"

info() {
    echo -e "${BLUE}[INFO]${NC} $*"
}

success() {
    echo -e "${GREEN}[SUCCESS]${NC} $*"
}

warn() {
    echo -e "${YELLOW}[WARN]${NC} $*"
}

error() {
    echo -e "${RED}[ERROR]${NC} $*" >&2
}

fatal() {
    error "$*"
    exit 1
}

# Ensure a path is writable by the current user; auto-fix via docker or sudo if needed
ensure_writable() {
    local target="$1"
    [[ -e "${target}" ]] || return 0
    if [[ ! -w "${target}" ]]; then
        warn "Path '${target}' is not writable by current user ($(whoami)). Fixing permissions..."
        if command -v docker &>/dev/null && docker info &>/dev/null; then
            docker run --rm -v "${target}:/target" alpine chmod -R ugo+rwX /target 2>/dev/null || true
        elif command -v sudo &>/dev/null; then
            sudo chmod -R ugo+rwX "${target}" 2>/dev/null || true
        fi
    fi
}

# ------------------------------------------------------------------------------
# Preflight Validation
# ------------------------------------------------------------------------------
check_prerequisites() {
    # Check Pickit repo directory
    if [[ ! -d "${PICKIT_REPO_DIR}" ]]; then
        fatal "Pickit integration directory not found at: ${PICKIT_REPO_DIR}"
    fi

    # Check Docker installation
    if ! command -v docker &>/dev/null; then
        if [[ -f "/.dockerenv" ]]; then
            local host_ws
            host_ws="$(awk '$5=="/home/fm" {print $4}' /proc/self/mountinfo 2>/dev/null || true)"
            host_ws="${host_ws:-<host_repo_path>}"
            fatal "Docker is not available inside this Dev Container (${HOSTNAME}).\nThe Pickit bridge manages external Docker containers and must be executed in a terminal on your HOST machine:\n  cd ${host_ws}/workspace/external/Pickit-Isaac-Sim-integration && ./scripts/pickit_bridge.sh ${ACTION:---start}"
        fi
        fatal "Docker command not found! Ensure Docker Engine is installed and running on your host machine."
    fi

    # Detect Docker Compose and test daemon connectivity
    if docker compose version &>/dev/null; then
        DOCKER_COMPOSE="docker compose"
    elif command -v docker-compose &>/dev/null && docker-compose version &>/dev/null; then
        DOCKER_COMPOSE="docker-compose"
    elif sudo docker compose version &>/dev/null; then
        warn "Docker requires elevated privileges for current user ($(whoami)). Using 'sudo docker compose'."
        DOCKER_COMPOSE="sudo docker compose"
    elif command -v docker-compose &>/dev/null && sudo docker-compose version &>/dev/null; then
        warn "docker-compose requires elevated privileges. Using 'sudo docker-compose'."
        DOCKER_COMPOSE="sudo docker-compose"
    else
        fatal "Docker Compose is required but not functioning. Ensure the Docker daemon is running."
    fi

    # Ensure external network 'ci_net' exists
    if command -v docker &>/dev/null && docker info &>/dev/null; then
        if ! docker network inspect ci_net &>/dev/null; then
            info "Docker network 'ci_net' not found. Creating external network 'ci_net'..."
            docker network create ci_net >/dev/null || true
            success "Docker network 'ci_net' created."
        fi
    fi

    # Ensure repository directory is writable
    ensure_writable "${PICKIT_REPO_DIR}"

    # Check .env file
    if [[ ! -f "${ENV_FILE}" ]]; then
        if [[ -f "${ENV_EXAMPLE}" ]]; then
            warn ".env file not found in ${PICKIT_REPO_DIR}."
            info "Creating default .env from .env.example..."
            if ! cp "${ENV_EXAMPLE}" "${ENV_FILE}" 2>/dev/null; then
                warn "Direct copy failed due to permissions. Attempting container-assisted creation..."
                if command -v docker &>/dev/null && docker info &>/dev/null; then
                    docker run --rm -v "${PICKIT_REPO_DIR}:/repo" alpine sh -c "cp /repo/.env.example /repo/.env && chmod 666 /repo/.env"
                else
                    sudo cp "${ENV_EXAMPLE}" "${ENV_FILE}"
                    sudo chmod 666 "${ENV_FILE}"
                fi
            else
                chmod 666 "${ENV_FILE}" 2>/dev/null || true
            fi
            warn "Please verify ${ENV_FILE} matches your network (ROS_DOMAIN_ID, PICKIT_ROS2_IP, PICKIT_ZENOH_PORT)."
        else
            fatal ".env file missing and no .env.example found in ${PICKIT_REPO_DIR}."
        fi
    fi

    # Prevent git 'detected dubious ownership' errors in container or host multi-user environments
    if command -v git &>/dev/null; then
        git config --global --add safe.directory "*" 2>/dev/null || true
        git config --global --add safe.directory "${PICKIT_REPO_DIR}" 2>/dev/null || true
    fi

    # Check Git Submodules (pickit-sim-camera-bridge is required by compose.yaml)
    local submodule_compose="${PICKIT_REPO_DIR}/docker/pickit-sim-camera-bridge/docker-compose.yaml"
    if [[ ! -f "${submodule_compose}" ]]; then
        warn "Submodule 'pickit-sim-camera-bridge' appears uninitialized."
        info "Initializing git submodules..."
        ensure_writable "${PICKIT_REPO_DIR}/docker"
        ensure_writable "${PICKIT_REPO_DIR}/.git/modules" 2>/dev/null || true
        if ! (cd "${PICKIT_REPO_DIR}" && git -c safe.directory='*' submodule update --init --recursive); then
            warn "Pinned submodule commit fetch failed (upstream history may have been rewritten). Falling back to remote tracking branches..."
            (
                cd "${PICKIT_REPO_DIR}"
                git -c safe.directory='*' submodule update --init --remote --recursive || true
                if [[ -d "docker/pickit-sim-camera-bridge" ]]; then
                    git -c safe.directory='*' -C "docker/pickit-sim-camera-bridge" checkout -f main || true
                fi
                if [[ -d "isaacsim_workspace" ]]; then
                    git -c safe.directory='*' -C "isaacsim_workspace" checkout -f isaacsim_5.1 || true
                fi
            )
        fi
        if [[ ! -f "${submodule_compose}" ]]; then
            fatal "Failed to initialize submodules. Missing ${submodule_compose}"
        fi
        ensure_writable "${PICKIT_REPO_DIR}/docker"
        success "Submodules initialized successfully."
    fi
}

# ------------------------------------------------------------------------------
# Actions
# ------------------------------------------------------------------------------

# Build camera transport images
cmd_build() {
    check_prerequisites
    info "Building Pickit bridge images (ros2_pcd_publisher, zenoh-bridge)..."

    cd "${PICKIT_REPO_DIR}"
    if [[ -f "${ENV_FILE}" ]]; then
        set -a
        # shellcheck disable=SC1090
        source "${ENV_FILE}" 2>/dev/null || true
        set +a
    fi

    ${DOCKER_COMPOSE} --env-file "${ENV_FILE}" build ros2_pcd_publisher zenoh-bridge
    success "Pickit bridge images built successfully."
}

# Start the bridge services
cmd_start() {
    check_prerequisites
    info "Starting Pickit bridge services (ros2_pcd_publisher, zenoh-bridge)..."

    cd "${PICKIT_REPO_DIR}"
    # Export env variables for Compose if present
    if [[ -f "${ENV_FILE}" ]]; then
        set -a
        # shellcheck disable=SC1090
        source "${ENV_FILE}" 2>/dev/null || true
        set +a
    fi

    ${DOCKER_COMPOSE} --env-file "${ENV_FILE}" up -d ros2_pcd_publisher zenoh-bridge --no-deps --force-recreate
    success "Pickit bridge services started in background."
    info "Run '$0 --status' to check state or '$0 --logs' to inspect live output."
}

# Stop the bridge services
cmd_stop() {
    check_prerequisites
    info "Stopping Pickit bridge services..."
    cd "${PICKIT_REPO_DIR}"
    ${DOCKER_COMPOSE} stop ros2_pcd_publisher zenoh-bridge
    success "Pickit bridge services stopped."
}

# Clean development workspace and rebuild pcd_converter
cmd_clean_build() {
    check_prerequisites
    info "Executing clean rebuild of pcd_converter workspace..."

    cd "${PICKIT_REPO_DIR}"

    # 1. Stop the pcd publisher container
    info "Stopping ros2_pcd_publisher..."
    ${DOCKER_COMPOSE} stop ros2_pcd_publisher || true

    # 2. Delete build artifacts to trigger auto-build inside the container
    if [[ -d "${PCD_WS_DIR}" ]]; then
        info "Cleaning ${PCD_WS_DIR}/{build, install, log}..."
        local need_elevated_clean=0
        for d in "build" "install" "log"; do
            local dir_path="${PCD_WS_DIR}/${d}"
            if [[ -e "${dir_path}" ]]; then
                if ! rm -rf "${dir_path}" 2>/dev/null; then
                    need_elevated_clean=1
                fi
            fi
        done

        if [[ "${need_elevated_clean}" -eq 1 ]]; then
            warn "Standard rm failed (files likely owned by container root). Cleaning via Docker..."
            if command -v docker &>/dev/null && docker info &>/dev/null; then
                docker run --rm -v "${PCD_WS_DIR}:/ws" alpine rm -rf /ws/build /ws/install /ws/log
            else
                warn "Attempting cleanup with sudo..."
                sudo rm -rf "${PCD_WS_DIR}/build" "${PCD_WS_DIR}/install" "${PCD_WS_DIR}/log"
            fi
        fi
        success "Build directories cleaned."
    else
        warn "pcd_converter_ws directory not found at: ${PCD_WS_DIR}"
    fi

    # 3. Source environment & restart container with force-recreate
    if [[ -f "${ENV_FILE}" ]]; then
        set -a
        # shellcheck disable=SC1090
        source "${ENV_FILE}" 2>/dev/null || true
        set +a
    fi

    info "Relaunching ros2_pcd_publisher (auto-build will execute on start)..."
    ${DOCKER_COMPOSE} --env-file "${ENV_FILE}" up -d ros2_pcd_publisher --no-deps --force-recreate
    success "ros2_pcd_publisher recreated successfully."
    info "Follow the compilation and launch logs with: $0 logs"
}

# Restart the bridge
cmd_restart() {
    info "Restarting Pickit bridge services..."
    cmd_stop
    cmd_start
}

# Display status
cmd_status() {
    check_prerequisites
    cd "${PICKIT_REPO_DIR}"
    info "Current status of Pickit bridge containers:"
    ${DOCKER_COMPOSE} ps ros2_pcd_publisher zenoh-bridge
}

# Stream logs
cmd_logs() {
    check_prerequisites
    cd "${PICKIT_REPO_DIR}"
    ${DOCKER_COMPOSE} logs -f ros2_pcd_publisher zenoh-bridge
}

# Parameter management for zivid_to_simulated_camera
cmd_param_set() {
    local param="${1:-}"
    local val="${2:-}"
    if [[ -z "${param}" || -z "${val}" ]]; then
        fatal "Usage: $0 --param-set <parameter_name> <value>\nExample: $0 --param-set downsample_factor 3"
    fi
    info "Setting '${param}' = '${val}' on /zivid_to_simulated_camera..."
    docker exec ros2_pcd_publisher bash -lc "source /opt/ros/jazzy/setup.bash && ros2 param set /zivid_to_simulated_camera ${param} ${val}"
}

cmd_param_get() {
    local param="${1:-downsample_factor}"
    docker exec ros2_pcd_publisher bash -lc "source /opt/ros/jazzy/setup.bash && ros2 param get /zivid_to_simulated_camera ${param}"
}

cmd_set_quality() {
    local factor="${1:-3}"
    info "Configuring point cloud downsample_factor to ${factor}..."
    docker exec ros2_pcd_publisher bash -lc "source /opt/ros/jazzy/setup.bash && ros2 param set /zivid_to_simulated_camera downsample_factor ${factor}"
}

# Help / Usage
cmd_help() {
    echo -e "${CYAN}Pickit Isaac Sim Interface Manager${NC}"
    echo ""
    echo "Usage: $0 [OPTION] [ARGS...]"
    echo ""
    echo "Lifecycle Options:"
    echo "  --build                 Build or rebuild camera transport images"
    echo "  --start                 Start ros2_pcd_publisher and zenoh-bridge (detached)"
    echo "  --stop                  Stop running bridge containers"
    echo "  --restart               Restart bridge services"
    echo "  --clean-build           Wipe pcd_converter build/install/log and force-recreate"
    echo "  --status                Show current container status"
    echo "  --logs                  Tail live logs from both bridge containers"
    echo ""
    echo "Parameter Options (Live Dynamic Tuning):"
    echo "  --set-quality <1-4>     Set decimation factor (3 = recommended 342x214, 4 = 256x160)"
    echo "  --param-set <p> <v>     Set arbitrary ROS 2 param on /zivid_to_simulated_camera"
    echo "  --param-get [p]         Get current param value (defaults to downsample_factor)"
    echo "  --help, -h              Display this help message"
    echo ""
    echo "Target directory: ${PICKIT_REPO_DIR}"
}

# ------------------------------------------------------------------------------
# Entrypoint
# ------------------------------------------------------------------------------
ACTION="${1:---help}"

case "${ACTION}" in
    --build|--build-images|build|build-images)
        cmd_build
        ;;
    --start|--up|start|up)
        cmd_start
        ;;
    --stop|--down|stop|down)
        cmd_stop
        ;;
    --clean-build|--rebuild|clean-build|rebuild)
        cmd_clean_build
        ;;
    --restart|restart)
        cmd_restart
        ;;
    --status|--ps|status|ps)
        cmd_status
        ;;
    --logs|logs)
        cmd_logs
        ;;
    --set-quality|--quality|set-quality|quality)
        cmd_set_quality "${2:-3}"
        ;;
    --param-set|param-set)
        cmd_param_set "${2:-}" "${3:-}"
        ;;
    --param-get|param-get)
        cmd_param_get "${2:-downsample_factor}"
        ;;
    --help|-h|help)
        cmd_help
        ;;
    *)
        error "Unknown option: ${ACTION}"
        cmd_help
        exit 1
        ;;
esac
