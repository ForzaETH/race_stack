#!/bin/bash
# Usage: record_calib.sh [name]
# Records stereo images + IMU into bags/<name> (default calib_<MMDD>_<HHMM>), one bag for both Kalibr steps (camera,
# then camera-IMU), and converts it for Kalibr when recording stops (Ctrl-C); only the ROS1 copy in
# bags/<name>_kalibr/ is kept. Start the camera first with start_camera.sh.

topics=(/camera/camera/infra1/image_rect_raw /camera/camera/infra2/image_rect_raw /camera/camera/imu)

here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
repo=$(cd "$here/../.." && pwd)
out=$repo/bags/${1:-calib_$(date +%m%d_%H%M)}
# the Kalibr folder is <name>_kalibr and the printed commands are not quoted, so keep names plain
name=$(basename "$out")
[[ $name =~ ^[A-Za-z0-9_.-]+$ && $name != *_kalibr ]] \
  || { echo "bag name '$name': use only letters, digits, _ . - and do not end it in _kalibr" >&2; exit 1; }
if [ -e "$out" ] || [ -e "${out}_kalibr" ]; then
  read -r -p "$out already exists, overwrite? [y/N] " ans
  [[ $ans == [yY] ]] || exit 1
  rm -rf "$out" "${out}_kalibr"
fi

# an empty bag is only noticed after a long Kalibr run, so check every topic publishes before recording
for t in "${topics[@]}"; do
  timeout 5 ros2 topic echo --once "$t" > /dev/null 2>&1 \
    || { echo "no message on $t within 5 s, is start_camera.sh running?" >&2; exit 1; }
done

echo "Board fixed, camera in hand, 0.3-0.6 m from the board. Start and end at rest.
Move continuously at a moderate pace: sweep the board through the whole image incl. the corners, tilt and roll the
camera about all axes (~+-30 deg), move closer and further away. Board in view of both cameras and sharp: if it
blurs, add light rather than moving slower."
echo "recording to $out, Ctrl-C to stop"

# ros2 bag record exits cleanly on SIGINT; the no-op trap keeps this script alive to convert afterwards
trap ':' INT
ros2 bag record -o "$out" "${topics[@]}"
trap - INT

[ -f "$out/metadata.yaml" ] || { echo "no bag written" >&2; exit 1; }
exec "$here/convert_bag.sh" "$out"
