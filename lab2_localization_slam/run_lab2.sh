#!/usr/bin/env bash
set -eo pipefail

lab="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ "${1:-}" == --docker ]]; then
    shift
    image=aura-lab2:jazzy
    graphics=()
    for arg in "$@"; do
        if [[ "$arg" == --rviz ]]; then
            image=aura-lab2:jazzy-rviz
            if ! docker image inspect "$image" >/dev/null 2>&1; then
                echo "Build the RViz image first: bash install_lab2.sh --docker --rviz" >&2
                exit 1
            fi
            if [[ -z "${DISPLAY:-}" || ! -d /tmp/.X11-unix ]]; then
                echo "RViz needs an X11/XWayland display. Use a graphical Linux session or WSLg." >&2
                exit 1
            fi
            graphics=(--hostname "$(hostname)" -e "DISPLAY=$DISPLAY" -e QT_QPA_PLATFORM=xcb
                -e QT_X11_NO_MITSHM=1 -e LIBGL_ALWAYS_SOFTWARE=1
                --mount "type=bind,src=/tmp/.X11-unix,dst=/tmp/.X11-unix,readonly")
            authority="${XAUTHORITY:-$HOME/.Xauthority}"
            if [[ -r "$authority" ]]; then
                graphics+=(-e XAUTHORITY=/tmp/aura-xauthority
                    --mount "type=bind,src=$authority,dst=/tmp/aura-xauthority,readonly")
            fi
            break
        fi
    done
    mkdir -p "$lab/results"
    container="$(docker create --init --network none "${graphics[@]}" \
        --mount "type=bind,src=$lab,dst=/lab,readonly" \
        --workdir /tmp -e HOME=/tmp -e MPLCONFIGDIR=/tmp/aura-mpl \
        -e ROS_LOG_DIR=/tmp/aura-ros-logs -e PYTHONDONTWRITEBYTECODE=1 -e PYTHONPATH=/lab \
        -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e OPENBLAS_NUM_THREADS=1 \
        "$image" bash -ec 'mkdir -p /tmp/results; source /opt/aura-lab2/install/local_setup.bash; exec /usr/bin/python3 -m aura_lab2 "$@"' lab2 "$@")"
    staging=
    cleanup() {
        docker rm -f "$container" >/dev/null 2>&1 || true
        if [[ -n "$staging" ]]; then rm -rf -- "$staging"; fi
    }
    trap cleanup EXIT
    trap 'exit 130' INT
    trap 'exit 143' TERM
    docker start --attach "$container"
    status="$(docker inspect --format '{{.State.ExitCode}}' "$container")"
    if (( status != 0 )); then exit "$status"; fi
    staging="$(mktemp -d "$lab/results/.pending-XXXXXXXX")"
    docker cp "$container:/tmp/results/." "$staging"
    for folder in "$staging"/*; do
        target="$lab/results/${folder##*/}"
        if ! mv -nT -- "$folder" "$target" || [[ -e "$folder" ]]; then
            echo "Could not publish the report to $target." >&2
            exit 1
        fi
    done
    exit
fi

runtime="$lab/.aura_runtime"
if [[ ! -r /opt/ros/jazzy/setup.bash || ! -r "$runtime/install/local_setup.bash" ]]; then
    echo "Run $lab/install_lab2.sh first, or use --docker with both scripts." >&2
    exit 1
fi
source /opt/ros/jazzy/setup.bash
source "$runtime/install/local_setup.bash"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
export OPENBLAS_NUM_THREADS="${AURA_LAB2_BLAS_THREADS:-1}"
cd "$lab"
exec /usr/bin/python3 -m aura_lab2 "$@"
