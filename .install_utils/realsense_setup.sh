#! /bin/bash
set -eo pipefail

ARCH=$(dpkg --print-architecture)
if [ "$ARCH" != "amd64" ] && [ "$ARCH" != "arm64" ]; then
    echo "No librealsense packages published for $ARCH, skipping."
    exit 0
fi

mkdir -p /etc/apt/keyrings

# Download and dearmor
CODENAME=$(lsb_release -cs)
INTEL_REPO=https://librealsense.realsenseai.com/Debian/apt-repo
if curl -sfI -o /dev/null "$INTEL_REPO/dists/$CODENAME/main/binary-$ARCH/Packages"; then
    curl -sSf https://librealsense.realsenseai.com/Debian/librealsenseai.asc | \
    gpg --dearmor | tee /etc/apt/keyrings/librealsenseai.gpg > /dev/null
    echo "deb [arch=${ARCH} signed-by=/etc/apt/keyrings/librealsenseai.gpg] $INTEL_REPO $CODENAME main" | \
    tee /etc/apt/sources.list.d/librealsense.list
    apt-get update
    apt-get -y install librealsense2-utils librealsense2-dev librealsense2-dbg

    # librealsense2-dkms is only published in the amd64 index and builds a kernel
    # module, so it is neither available nor useful on arm64.
    if [ "$ARCH" = "amd64" ]; then
        apt-get -y install librealsense2-dkms
    fi
else
    echo "No Intel librealsense packages for $CODENAME/$ARCH, using ros-${ROS_DISTRO}-librealsense2 only."
    apt-get update
fi

# ROS 2 wrapper (ros-${ROS_DISTRO}-realsense2-camera & co.)
apt-get -y install "ros-${ROS_DISTRO}-realsense2-*"

