# Camera calibration (RealSense → Basalt)

Produces `state_estimation/config/<camera>_calib_<car>.json`: stereo intrinsics, stereo extrinsics and the
camera–IMU transform of the RealSense, the calibration Basalt VIO loads. Everything in it is internal to the camera, so
only the camera is needed, plugged into a laptop over USB. The mount on the car (camera → `base_link`) is not part of
it, it lives in `stack_master/config/<car>/static_transforms.yaml`.

| Step | Where | Command |
|---|---|---|
| 1. Start the camera | devcontainer | `start_camera.sh [d435\|d436\|d455]` |
| 2. Record + convert the bag | devcontainer | `record_calib.sh` |
| 3. Camera calibration + check | host, then devcontainer | Kalibr command printed by step 2, `kalibr_to_basalt.py --check` |
| 4. Camera–IMU calibration | host | Kalibr command printed by step 2 |
| 5. Convert to Basalt | devcontainer | `kalibr_to_basalt.py` |

All scripts are in `state_estimation/calibration/`; bags go to `bags/` (git-ignored).

## Setup (once)

* **Kalibr image**, on the host (Kalibr is ROS1 only and the devcontainer has no Docker):
  ```shell
  git clone https://github.com/ethz-asl/kalibr && cd kalibr
  docker build -t kalibr -f Dockerfile_ros1_20_04 .
  ```
* **Target**: Target is the 10x7 april grid
* **Camera model**: set `CAMERA_MODEL=d435|d436|d455` in `.env` (default `d436`). It selects
  `stack_master/config/camera/<model>_config.yaml` for the driver and `state_estimation/config/<model>_calib_<car>.json` for
  Basalt. Recreate the container after changing `.env`.

## Steps

**1. Start the camera.** Use `start_camera.sh`. Check the image with
`ros2 run rqt_image_view rqt_image_view /camera/camera/infra1/image_rect_raw`: there should be no dot pattern, and the board should be sharp while moving.

**2. Bag.** Use `record_calib.sh`. Put board against flat surface, move camera in xyz and roll, pitch, yaw. Make sure all tags remain in view. Make sure motion is smooth.

Ctrl-C stops the recording, converts the bag to ROS1 (`bags/<name>_kalibr/<name>.bag`), deletes the ROS2 bag once
every message is verified in the ROS1 one, and prints the commands of steps 3–5 with the paths filled in
(`convert_bag.sh bags/<name>` prints them again).
Both Kalibr steps run on this one bag; Kalibr writes its results next to the ROS1 bag.

**3. Camera calibration + check.** Run the printed `kalibr_calibrate_cameras` command on the host from inside the repo → `<name>-camchain.yaml`, `-results-cam.txt`, `-report-cam.pdf`. Then check it in the devcontainer:
```shell
python3 state_estimation/calibration/kalibr_to_basalt.py --check [<name>] [--camera d436]
```
`<name>` is the bag name (e.g. `calib_1209_1645`); without it the newest calibration in `bags/` is used, same in
step 5. Runs the camera checks of step 5 (baseline, resolution, fx ≈ fy), prints how far the distortion moves the image
border and the reprojection errors; writes nothing.

**4. Camera–IMU calibration.** Run the printed `kalibr_calibrate_imu_camera` command on the host. It uses
the camchain of step 3 and the noise model `imu/realsense_d4xx.yaml` → `<name>-camchain-imucam.yaml`,
`-results-imucam.txt`, `-report-imucam.pdf`

**5. Convert to Basalt.**
```shell
python3 state_estimation/calibration/kalibr_to_basalt.py [<name>] [--camera d436] [--car NUCx]
```
`--camera` defaults to `$CAMERA_MODEL`, `--car` to `$RACECAR_VERSION`. Writes `state_estimation/config/<camera>_calib_<car>.json`.
* Converts: Kalibr's `T_cam_imu` inverted into Basalt's `T_imu_cam`, intrinsics (Kalibr `pinhole-radtan` → Basalt
  `pinhole-radtan8`, the same model with the extra coefficients k3–k6 = 0; `pinhole-equi` → `kb4`), the camera–IMU
  time shift.
* Fixed values: IMU noise is always the bag-tuned values of `d435_calib_NUC6.json` (`BASALT_IMU_NOISE` in the script),
  not the Kalibr ones. `calib_accel_bias`/`calib_gyro_bias` are zero (per IMU unit, not from Kalibr).
* Checks: stereo baseline against the datasheet (50 mm D435/D436, 95 mm D455; off means a wrong `tagSize`), IMU offset
  < 10 cm and rotation < 5°, time shift < 10 ms, resolution equal to `depth_module.infra_profile` in the camera config,
  fx ≈ fy. It prints the old and new values side by side and writes nothing if a check fails or the file exists
  (`--force` for both).
