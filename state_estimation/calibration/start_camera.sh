#!/bin/bash
# Usage: start_camera.sh [d435|d436|d455]
# Starts the RealSense driver on its own (no car bringup) with the production config of the camera, so the
# calibration uses the same streams, resolution and exposure settings (auto exposure, IR emitter off) as Basalt.
# Check the image before recording: ros2 run rqt_image_view rqt_image_view /camera/camera/infra1/image_rect_raw
# camera defaults to $CAMERA_MODEL, else d436.

camera=${1:-${CAMERA_MODEL:-d436}}

repo=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
config=$repo/stack_master/config/camera/${camera}_config.yaml
[ -f "$config" ] || { echo "no camera config $config" >&2; exit 1; }

echo "camera $camera, config $config"
exec ros2 run realsense2_camera realsense2_camera_node --ros-args \
  -r __ns:=/camera -r __node:=camera \
  --params-file "$config"
