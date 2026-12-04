#!/usr/bin/env bash
set -eo pipefail

lab="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
case "${1:-}" in
    --docker)
        case "${2:-}:$#" in
            :1) image=(--tag aura-lab2:jazzy) ;;
            --rviz:2)
                rviz_base=osrf/ros:jazzy-desktop@sha256:2f520187e84304fffb60d19c9a7d8e2e79d563a6e579a090427e5994eb1b8c45
                image=(--tag aura-lab2:jazzy-rviz --build-arg "ROS_BASE=$rviz_base")
                ;;
            *) echo "Usage: $0 [--docker [--rviz]]" >&2; exit 2 ;;
        esac
        if ! command -v docker >/dev/null || ! docker info >/dev/null 2>&1; then
            echo "Start Docker Engine or enable Docker Desktop integration for this WSL2 distro." >&2
            exit 1
        fi
        trust=()
        if [[ -n "${AURA_LAB2_CA_BUNDLE:-}" ]]; then
            trust=(--secret "id=lab2_ca,src=$AURA_LAB2_CA_BUNDLE")
        fi
        docker build "${trust[@]}" "${image[@]}" -f "$lab/Dockerfile" "$lab/interfaces"
        exit
        ;;
    "") ;;
    *) echo "Usage: $0 [--docker [--rviz]]" >&2; exit 2 ;;
esac

source /etc/os-release
if [[ "${ID:-}" != ubuntu || "${VERSION_ID:-}" != 24.04 ]]; then
    echo "Native Lab 2 requires Ubuntu 24.04 (including WSL2). On another Linux distro, use $0 --docker." >&2
    exit 1
fi

packages=(ros-jazzy-ros-base ros-jazzy-rosidl-default-generators
          python3-colcon-common-extensions python3-numpy python3-matplotlib)
if ! dpkg-query -W -f='${db:Status-Status}\n' "${packages[@]}" 2>/dev/null | awk -v expected="${#packages[@]}" '
    $0 != "installed" { missing = 1 }
    END { exit (missing || NR != expected) }
'; then
    root=(sudo env DEBIAN_FRONTEND=noninteractive)
    if [[ "$EUID" == 0 ]]; then root=(env DEBIAN_FRONTEND=noninteractive); fi
    "${root[@]}" apt-get update
    if ! apt-cache show python3-matplotlib >/dev/null 2>&1; then
        "${root[@]}" apt-get install -y software-properties-common
        "${root[@]}" add-apt-repository -y universe
    fi
    if ! dpkg-query -W -f='${db:Status-Status}\n' ros2-apt-source 2>/dev/null | grep -qx installed; then
        "${root[@]}" apt-get install -y curl ca-certificates
        tmp="$(mktemp -d)"
        trap 'rm -rf -- "$tmp"' EXIT
        release=1.3.0
        archive="ros2-apt-source_${release}.noble_all.deb"
        curl --fail --silent --show-error --location --retry 3 \
            "https://github.com/ros-infrastructure/ros-apt-source/releases/download/$release/$archive" \
            --output "$tmp/$archive"
        (cd "$tmp" && printf '%s  %s\n' f31d84adf5054c7d60ded0e82c0f776a77ea33af53d08f40b9ad7c94cca55296 "$archive" | sha256sum --check)
        "${root[@]}" dpkg -i "$tmp/$archive"
        "${root[@]}" apt-get update
    fi
    "${root[@]}" apt-get install -y "${packages[@]}"
fi

runtime="$lab/.aura_runtime"
mkdir -p "$runtime"
cd "$runtime"
source /opt/ros/jazzy/setup.bash
colcon --log-base log build --base-paths "$lab/interfaces" --packages-select aura_lab2_msgs
source "$runtime/install/local_setup.bash"
/usr/bin/python3 -c 'import matplotlib, numpy, rclpy; from aura_lab2_msgs.msg import LandmarkObservation, SensorFrame, SlamEstimate; SensorFrame(landmarks=[LandmarkObservation()]); SlamEstimate()'
echo "Lab 2 installed. Run $lab/run_lab2.sh"
