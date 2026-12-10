#!/bin/bash
set -e

# Default values
USE_GPU=false
ACTION="enter"

usage() {
    echo "Usage: $0 [-g] [-r] [-h]"
    echo "  -g    Enable GPU support"
    echo "  -r    Rebuild container (removes existing container and rebuilds image)"
    echo "  -h    Display help"
    exit 1
}

# Parse options
while getopts "grh" opt; do
    case ${opt} in
        g) USE_GPU=true ;;
        r) ACTION="rebuild" ;;
        h) usage ;;
        \?) echo "Invalid option: -${OPTARG}" >&2; usage ;;
    esac
done
shift $((OPTIND - 1))

# Set container and image names based on GPU flag
if [ "$USE_GPU" = true ]; then
    CONTAINER_NAME="lunabotics_gpu_dev"
    IMAGE_NAME="test-zed"
else
    CONTAINER_NAME="lunabotics_cpu_dev"
    IMAGE_NAME="lunabotics_dev"
fi

# Detect host architecture
HOST_ARCH=$(uname -m)
IS_JETSON=false
if [ "$HOST_ARCH" = "aarch64" ] || [ "$HOST_ARCH" = "arm64" ]; then
    IS_JETSON=true
fi

echo "Host Arch:   $HOST_ARCH (Jetson: $IS_JETSON)"
echo "GPU Enabled: $USE_GPU"
echo "Action:      $ACTION"
echo "Container:   $CONTAINER_NAME"
echo "Image:       $IMAGE_NAME"

# 1. Handle Rebuild or Missing Image
IMAGE_EXISTS=$(docker images -q "$IMAGE_NAME" 2> /dev/null)

if [ "$ACTION" = "rebuild" ] || [ -z "$IMAGE_EXISTS" ]; then
    echo "--> Rebuilding image/container..."
    
    # Remove existing container if it exists
    if docker ps -a --format '{{.Names}}' | grep -q "^${CONTAINER_NAME}$"; then
        echo "Removing existing container ${CONTAINER_NAME}..."
        docker rm -f "$CONTAINER_NAME"
    fi

    if [ "$USE_GPU" = true ]; then
        if [ "$IS_JETSON" = true ]; then
            echo "Building Jetson (ARM64) GPU Image..."

            # Detect L4T version from /etc/nv_tegra_release if available, else default to r36.4.0
            L4T_MAJOR=36
            L4T_MINOR=4
            L4T_PATCH=0
            if [ -f /etc/nv_tegra_release ]; then
                L4T_MAJOR=$(sed -n 's/^# R\([0-9]*\).*/\1/p' /etc/nv_tegra_release)
                L4T_REV=$(sed -n 's/.*REVISION: \([0-9]*\.[0-9]*\).*/\1/p' /etc/nv_tegra_release)
                L4T_MINOR=${L4T_REV%%.*}
                L4T_PATCH=${L4T_REV#*.}
            fi

            # NVIDIA NGC publishes l4t-jetpack:r36.4.0 for the r36.4.x / r36.5.x stream
            if [ "$L4T_MAJOR" -eq 36 ] && [ "$L4T_MINOR" -ge 4 ]; then
                JETSON_BASE_IMAGE="${JETSON_BASE_IMAGE:-nvcr.io/nvidia/l4t-jetpack:r36.4.0}"
                ZED_L4T_MINOR=4
            else
                JETSON_BASE_IMAGE="${JETSON_BASE_IMAGE:-nvcr.io/nvidia/l4t-jetpack:r${L4T_MAJOR}.${L4T_MINOR}.0}"
                ZED_L4T_MINOR="$L4T_MINOR"
            fi

            echo "Detected L4T: R${L4T_MAJOR}.${L4T_MINOR}.${L4T_PATCH} (Base: ${JETSON_BASE_IMAGE})"

            docker build \
                --no-cache \
                --build-arg BASE_IMAGE="$JETSON_BASE_IMAGE" \
                -f docker/Dockerfile.dev \
                -t "lunabotics_dev" .

            docker build \
                --no-cache \
                --build-arg BASE_IMAGE=lunabotics_dev \
                --build-arg L4T_MAJOR_VERSION="$L4T_MAJOR" \
                --build-arg L4T_MINOR_VERSION="$ZED_L4T_MINOR" \
                --build-arg L4T_PATCH_VERSION="$L4T_PATCH" \
                --build-arg ZED_SDK_MAJOR=5 \
                --build-arg ZED_SDK_MINOR=5 \
                -f docker/Dockerfile.zed.arm64 \
                -t "$IMAGE_NAME" .
        else
            echo "Building x86_64 GPU Image..."
            docker build \
                --no-cache \
                --build-arg BASE_IMAGE=docker.io/nvidia/cuda:13.2.1-cudnn-devel-ubuntu24.04 \
                -f docker/Dockerfile.dev \
                -t "lunabotics_dev" .

            docker build \
                --no-cache \
                --build-arg BASE_IMAGE=lunabotics_dev \
                --build-arg CUDA_MAJOR=13 \
                --build-arg CUDA_MINOR=2 \
                --build-arg ZED_SDK_MAJOR=5 \
                --build-arg ZED_SDK_MINOR=5 \
                -f docker/Dockerfile.zed.amd64 \
                -t "$IMAGE_NAME" .
        fi
    else
        echo "Building CPU Image..."
        docker build \
            --no-cache \
            --build-arg BASE_IMAGE=docker.io/ubuntu:24.04 \
            -f docker/Dockerfile.dev \
            -t "$IMAGE_NAME" .
    fi
fi

# Allow container root to connect to host X server for GUI/visualizers
if [ -n "$DISPLAY" ]; then
    xhost +local:root > /dev/null 2>&1 || true
fi

# 3. Attach, Start, or Run Container
if docker ps --format '{{.Names}}' | grep -q "^${CONTAINER_NAME}$"; then
    echo "--> Attaching to existing running container: ${CONTAINER_NAME}"
    if [ "$USE_GPU" = true ]; then
        docker exec "$CONTAINER_NAME" /bin/bash -c 'grep -q "/usr/local/zed/venv/bin/activate" /root/.bashrc 2>/dev/null || echo "source /usr/local/zed/venv/bin/activate" >> /root/.bashrc' 2>/dev/null || true
    fi
    docker exec -it "$CONTAINER_NAME" /bin/bash

elif docker ps -a --format '{{.Names}}' | grep -q "^${CONTAINER_NAME}$"; then
    echo "--> Starting existing stopped container: ${CONTAINER_NAME}"
    docker start -ai "$CONTAINER_NAME"

else
    echo "--> Creating and starting new container: ${CONTAINER_NAME}"
    
    # Common flags shared across both CPU and GPU execution
    COMMON_RUN_ARGS=(
        -it
        --name "$CONTAINER_NAME"
        --privileged
        -e DISPLAY="$DISPLAY"
        -e FASTFASTRTPS_DEFAULT_PROFILES_FILE=/usr/local/share/middleware_profiles/rtps_udp_profile.xml
        -p 8765:8765
        -p 8766:8766
        -p 8767:8767
        -p 49153:49153
        -v "$(pwd -P):/workspaces/isaac_ros-dev"
        -w /workspaces/isaac_ros-dev
        -v /dev/input:/dev/input
    )

    if [ "$USE_GPU" = true ]; then
        if [ -n "$DISPLAY" ]; then
            xhost +local:root > /dev/null 2>&1 || true
        fi
        if [ "$IS_JETSON" = true ]; then
            GPU_ARGS=(--runtime nvidia)
        else
            GPU_ARGS=(--gpus all)
        fi
        docker run "${COMMON_RUN_ARGS[@]}" \
            "${GPU_ARGS[@]}" \
            -v /tmp/.X11-unix:/tmp/.X11-unix \
            -v /dev/bus/usb:/dev/bus/usb \
            -v /usr/local/zed/resources:/usr/local/zed/resources \
            -v /usr/local/zed/settings:/usr/local/zed/settings \
            "$IMAGE_NAME" \
            /bin/bash -c 'grep -q "/usr/local/zed/venv/bin/activate" /root/.bashrc 2>/dev/null || echo "source /usr/local/zed/venv/bin/activate" >> /root/.bashrc; exec /bin/bash'
    else
        docker run "${COMMON_RUN_ARGS[@]}" \
            --cap-add NET_ADMIN \
            "$IMAGE_NAME" \
            /bin/bash
    fi
fi