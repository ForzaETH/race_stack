#!/bin/bash
# Usage: convert_bag.sh bags/<name>
# Converts a calibration bag to ROS1 for Kalibr (bags/<name> -> bags/<name>_kalibr/<name>.bag; Kalibr writes its
# results next to that bag), deletes the ROS2 bag once every message is verified in the ROS1 bag, and prints the
# Kalibr commands. Called by record_calib.sh; run it again on bags/<name> to print the commands (works without the
# ROS2 bag). Needs `pip install rosbags` (installed in the devcontainer).

arg=${1%/}
arg=${arg%_kalibr}   # accept bags/<name> and bags/<name>_kalibr
[ -n "$arg" ] || { echo "usage: $0 bags/<name>" >&2; exit 1; }

repo=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
src=$(realpath -m "$arg")
name=$(basename "$src")
dst_dir=${src}_kalibr
dst=$dst_dir/$name.bag

if [ ! -f "$dst" ]; then
  [ -f "$src/metadata.yaml" ] || { echo "neither a ROS2 bag $src nor a ROS1 bag $dst" >&2; exit 1; }
  mkdir -p "$dst_dir"
  rosbags-convert --src "$src" --dst "$dst" || { rm -f "$dst"; exit 1; }
  echo "converted to $dst"
  converted=1
fi

# messages per topic of the ROS1 bag, and whether the ROS2 bag (if still there) has exactly the same
counts=$(python3 -I - "$dst" "$src" <<'PY'
import sys
from pathlib import Path
from rosbags.rosbag1 import Reader as Reader1
from rosbags.rosbag2 import Reader as Reader2

def counts(reader):
    with reader as r:
        c = {}
        for con in r.connections:
            c[con.topic] = c.get(con.topic, 0) + con.msgcount
        return c

ros1 = counts(Reader1(Path(sys.argv[1])))
for topic, n in sorted(ros1.items()):
    print(f'  {topic}: {n}')
src = Path(sys.argv[2])
if not (src / 'metadata.yaml').exists():
    print('ros2: absent')
else:
    ros2 = counts(Reader2(src))
    print('ros2: match' if ros1 == ros2 else f'ros2: mismatch, ROS2 bag has {ros2}')
PY
) || { echo "cannot read $dst" >&2; exit 1; }
echo "ROS1 bag messages:"
grep -v '^ros2:' <<< "$counts"
case $(sed -n 's/^ros2: //p' <<< "$counts") in
  match) if [ -n "$converted" ]; then
           rm -rf "$src" && echo "every message is in the ROS1 bag, deleted the ROS2 bag $src"
         else
           echo "$dst predates this run, kept the ROS2 bag $src (delete $dst_dir and rerun to reconvert)"
         fi ;;
  absent) ;;
  *) echo "WARNING: the ROS1 bag differs from the ROS2 bag ($(sed -n 's/^ros2: //p' <<< "$counts")), kept both.
Delete $dst_dir and run this script again to reconvert." >&2
     exit 1 ;;
esac

# command for the host, paths relative to the repo root (mounted at /data)
rel() { realpath --relative-to="$repo" "$1"; }
calib=state_estimation/calibration
grep -q '/infra1/' <<< "$counts" && has_cam=1
grep -q '/camera/camera/imu' <<< "$counts" && has_imu=1

target=$calib/targets/aprilgrid_10x7.yaml
cam_step="rosrun kalibr kalibr_calibrate_cameras --bag $(rel "$dst") --target $target \
--models pinhole-radtan pinhole-radtan \
--topics /camera/camera/infra1/image_rect_raw /camera/camera/infra2/image_rect_raw --bag-freq 4.0 --dont-show-report"
camchain=$(rel "$dst_dir")/$name-camchain.yaml

if [ -z "$has_cam" ]; then
  echo "no infra images in $(rel "$dst"), not a calibration bag" >&2
  exit 1
fi

# Kalibr runs on the HOST (the devcontainer has no Docker), from the repo root mounted at /data
docker_cmd() {
  echo "docker run --rm -it --user \"\$(id -u):\$(id -g)\" -e HOME=/tmp -v \"\$(git rev-parse --show-toplevel)\":/data --entrypoint /bin/bash kalibr \\"
  echo "  -c \"source /catkin_ws/devel/setup.bash && cd /data && $1\""
}
camera=${CAMERA_MODEL:-<d435|d436|d455>}   # placeholder if unset: a wrong model fails the baseline check

cat <<EOF

1. Camera calibration, HOST terminal, anywhere inside the repo:

$(docker_cmd "$cam_step")

2. Check it, devcontainer:

python3 $calib/kalibr_to_basalt.py --check $name --camera $camera

   Also look at $(rel "$dst_dir")/$name-report-cam.pdf. Fix a failed check before going on: rerunning step 1 is
   cheap, the camera-IMU step is not.
EOF

if [ -n "$has_imu" ]; then
  imucam_step="rosrun kalibr kalibr_calibrate_imu_camera --bag $(rel "$dst") --target $target \
--cam $camchain --imu $calib/imu/realsense_d4xx.yaml --dont-show-report"
  cat <<EOF

3. Camera-IMU calibration, HOST terminal, anywhere inside the repo:

$(docker_cmd "$imucam_step")

4. Convert to Basalt, devcontainer:

python3 $calib/kalibr_to_basalt.py $name --camera $camera --car <NUCx>
EOF
fi
