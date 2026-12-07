#! /bin/bash
# Livox SDK-2 and livox_ros_driver2 in their own workspaces, similar to how basalt is installed

set -e
LIVOX_WS=/opt/livox_ws

# Livox-SDK2
git clone https://github.com/Livox-SDK/Livox-SDK2.git /tmp/Livox-SDK2
git -C /tmp/Livox-SDK2 checkout c0796f04c143143899c87a773d9f6b7136453c0b
cd /tmp/Livox-SDK2 && mkdir build && cd build
cmake .. && make "-j$(nproc)" && make install && ldconfig
rm -rf /tmp/Livox-SDK2

# livox_ros_driver2
mkdir -p "$LIVOX_WS/src"
cd "$LIVOX_WS"
git clone --depth 1 --branch 1.2.6 https://github.com/Livox-SDK/livox_ros_driver2.git "$LIVOX_WS/src/livox_ros_driver2"
if [ -f "/opt/ros/${ROS_DISTRO}/install/setup.bash" ]; then
  # shellcheck source=/dev/null
  source "/opt/ros/${ROS_DISTRO}/install/setup.bash"
else
  # shellcheck source=/dev/null
  source "/opt/ros/${ROS_DISTRO}/setup.bash"
fi

apt update && rosdep update && rosdep install --from-paths "$LIVOX_WS/src" --ignore-src -y
"$LIVOX_WS/src/livox_ros_driver2/build.sh" "${ROS_DISTRO}"

# Build always reports success even when colcon fails so we add this
test -d "$LIVOX_WS/install/livox_ros_driver2"
