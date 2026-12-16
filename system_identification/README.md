# System Identification

Lateral (tire) identification lives in `lateral/`:

- `on_track_sysid/`: git submodule of [On-Track-SysID](https://github.com/ForzaETH/On-Track-SysID), the ROS-free algorithms (on-track and steady-state identification, steering LUT generation).
- `lateral_sysid_ros/`: ROS 2 nodes and tools around it. They read and write everything through `forza_config_ros`.
- `steering_lookup/`: the LUT reader used by the MAP controller.

Longitudinal experiments live in `longitudinal/longitudinal_sysid_ros/`.

Results go to `stack_master/config/<racecar_version>/`:

- `pacejka/<floor>/default.yaml`: the identified tires.
- `LUT/<floor>/default.csv`: the steering look-up table.
- `pacejka/<floor>/data/`: fit plots and, optionally, raw data.

`default.*` are symlinks into `archive/`, so earlier results stay available. `car_model.yaml` (mass, inertia, geometry, actuator mappings) is maintained by hand.

## Setup

```shell
git submodule update --init system_identification/lateral/on_track_sysid
rosdep install --from-paths ~/ws/src --ignore-src -y   # torch (python3-torch), only needed for on-track identification
```

## On-track identification (about a minute of driving)

1. Start `base_system` with the right `racecar_version` and `floor`. Start any controller that drives the car.
2. Run:
   ```shell
   ros2 launch lateral_sysid_ros on_track_sysid_launch.xml
   ```
3. Drive normally. The node collects `data_duration` (default 50 s) of samples above 1 m/s from `/state_estimation/odom` and `/drive`.
4. Wait for training to finish. The node then writes the tires and the LUT, and exits.
5. Check the fit plots in `pacejka/<floor>/data/`. `LUT/` and `pacejka/` are git-ignored, so results stay local to the car. To share a result as a new default, add it explicitly: `git add -f <file>`.

Parameters are in `lateral_sysid_ros/config/on_track.yaml`. To identify from a recorded bag instead, start `base_system` and run the launch file with `use_sim_time:=true`. Then replay the bag with `ros2 bag play <bag> --clock`.

## Steady-state identification (needs space, gives better tire data)

1. Start `base_system`, then record a bag:
   ```shell
   ros2 bag record /state_estimation/odom /drive /imu
   ```
   Add `/vesc/commands/servo/position` if you want to use the servo commands.
2. Drive at constant speed with a slow steering ramp:
   ```shell
   ros2 launch lateral_sysid_ros steering_ramp_launch.xml
   ```
   Settings are in `config/steering_ramp.yaml`. Stop the bag when the node warns.
3. Identify:
   ```shell
   ros2 run lateral_sysid_ros steady_state_from_bag <bag> [<bag> ...] --car <NUCx> --floor <floor>
   ```
   Pass `--servo-topic /vesc/commands/servo/position` to use servo commands instead of `/drive`. Pass `--imu-topic ''` when there is no IMU in the car frame. Pass `--vy-at-cog` for simulation data.
4. Check `pacejka/<floor>/data/steady_state_fit.png`, then commit the new config.

## Maximum steering angle

1. Center the servo mechanically. Then find the servo positions where each side reaches full lock without straining the servo, and write them as `servo_min` / `servo_max` in `vesc.yaml`. Make sure full stick reaches them: widen `steering_min` / `steering_max` and the joystick `scale` if needed.
2. Start `base_system` and record a bag:
   ```shell
   ros2 bag record /car_state/pose /imu
   ```
   Meanwhile, drive slowly (about 0.5 m/s) at full lock: a few continuous circles to one side, then a few to the other.
3. Run:
   ```shell
   ros2 run lateral_sysid_ros max_steering_from_bag <bag> --car <NUCx> [--debug]
   ```
   It warns if the two radii differ (re-center the servo) or if you drove too fast. `--debug` plots the fits.
4. Copy the printed values into `car_model.yaml`, `vesc.yaml`, `*_mpc_params.yaml` and `joy_teleop.yaml`, then commit. `stack_master/test/test_configs.py` checks that the MPC steering limits match `vesc.yaml`.

## Speed to erpm

`speed_to_erpm_gain` in `vesc.yaml` turns the commanded speed into motor erpm and the measured erpm back into the odometry speed. The offset stays fixed; only the gain is identified.

1. Start `base_system` and record a bag:
   ```shell
   ros2 bag record /car_state/pose /sensors/core
   ```
   Meanwhile, drive slowly (0.5 to 1.5 m/s) and mostly straight, at a steady speed, for at least half a minute in total. Faster driving or hard acceleration makes the wheels slip, so those samples are left out.
2. Run:
   ```shell
   ros2 run lateral_sysid_ros speed_to_erpm_from_bag <bag> --car <NUCx> [--debug]
   ```
   It compares the localized speed with the motor erpm, both averaged over 1 s, on steady, nearly straight samples. `--debug` plots the selection and the fit.
3. Copy the printed `speed_to_erpm_gain` into `vesc.yaml`, then commit. The `actuation_manager` `speed_min` / `speed_max` must stay within the printed range; `stack_master/test/test_configs.py` checks it.

## Longitudinal Slip (Constant current step)

Constant motor current with centred steering for a short time, then a constant brake current. Real car only, and it needs a free straight.

The experiment commands the VESC directly, so it runs **without** `base_system`: the launch file includes `teleop_launch.xml` (VESC driver, joystick, manual driving, sensors, camera) and starts VIO itself. No `actuation_manager` limits apply to the experiment. VIO needs an image built with `USE_VIO=true`.

1. Stop `base_system`.
2. Set the currents and times in `longitudinal_sysid_ros/config/current_step.yaml`. Start low to understand how much space the experiment takes. The launch reads the installed copy: rebuild after each edit (`colcon build --packages-select longitudinal_sysid_ros`), unless the workspace is built with `--symlink-install`.
3. Run:
   ```shell
   ros2 launch longitudinal_sysid_ros current_step_launch.xml
   ```
4. Record a bag:
   ```shell
   ros2 bag record /sensors/core /sensors/imu/raw /basalt/odom /commands/motor/current /commands/motor/brake /tf /tf_static
   ```
5. Wait for VIO to publish `/basalt/odom`, then hold the autonomous deadman button. After `hold_time` with the servo centred, the car drives for `accel_time`, then brakes for `brake_time`, then the VESC driver holds the car at 0 erpm. Releasing the button brakes at once.
6. Drive the car back by hand with the human deadman, as in `base_system` (through `actuation_manager`, with its limits). The manual commands are dropped while an experiment runs.
7. Release the autonomous deadman and hold it again to repeat. Holding it through the end of a run does not start the next one, and neither does a joystick timeout.

If the node dies, the VESC driver commands 0 erpm `command_timeout` after the last command. `current_step.yaml` sets that to 0.05 s. The node refuses to run while anything else publishes `/commands/motor/speed`.

## Constant speed (longitudinal)

Straight at a constant speed for a while, then stop. Real car only, and it needs a free straight.

The experiment commands the speed on `/drive`, like the controller of `base_system`, so `actuation_manager` applies: the speed ramps at `max_acceleration` and `max_deceleration` from `vesc.yaml`, and the VESC speed controller holds it. It runs **without** `base_system`, whose controller also publishes on `/drive`: the launch file includes `teleop_launch.xml` and starts VIO itself. VIO needs an image built with `USE_VIO=true`.

1. Stop `base_system`.
2. Set the speed and times in `longitudinal_sysid_ros/config/constant_speed.yaml`. `drive_time` includes the acceleration, and `stop_time` should be at least `speed / max_deceleration`. Rebuild after each edit, unless the workspace is built with `--symlink-install`.
3. Run:
   ```shell
   ros2 launch longitudinal_sysid_ros constant_speed_launch.xml
   ```
4. Record a bag:
   ```shell
   ros2 bag record /sensors/core /sensors/imu/raw /basalt/odom /drive /ackermann_cmd_applied /commands/motor/speed /tf /tf_static
   ```
5. Wait for VIO to publish `/basalt/odom`, then hold the autonomous deadman button. The car drives straight at `speed` for `drive_time`, then decelerates to 0 for `stop_time`. Releasing the button stops at once, with an abrupt 0 speed command.
6. Drive the car back by hand with the human deadman, as in `base_system`.
7. Release the autonomous deadman and hold it again to repeat. Holding it through the end of a run does not start the next one, and neither does a joystick timeout.

To test several speeds without relaunching, change `speed` between runs, with `rqt_reconfigure` or:
```shell
ros2 param set /constant_speed speed 3.0
```
The value must be a float (`3.0`, not `3`), between 0 and 14 m/s. It applies from the next run, so each run holds one speed. `drive_time` and `stop_time` are fixed at launch: size `stop_time` for the highest speed.

The node refuses to run while anything else publishes `/drive`.

## Trigger drive (longitudinal)

Drive by hand with motor and brake current, as in a racing game. Real car only.

While the drive button (Square) is held, the right trigger (R2) commands motor current: any press starts at `min_current` (10 A, the least that moves the car) and full travel gives `max_current`. The left trigger (L2) commands brake current, from 0 to `max_brake_current`, and wins when both are pressed. With neither, the car coasts at 0 A. The left stick steers, full stick to full lock (`servo_min` / `servo_max` in `vesc.yaml`); `steering_scale` reduces it. A press starts driving only with both triggers released. Releasing the drive button hands back to manual driving with the human deadman. Like the current step, it commands the VESC directly, so no `actuation_manager` limits apply while the drive button is held.

1. Stop `base_system`: the launch file runs it itself, for state estimation and the lap analyser.
2. Check the joystick with `ros2 topic echo /joy`, against `config/trigger_drive.yaml`: `drive_button` (Square) is 3 on a PS4 or PS5 pad; `steering_axis` (left stick) must read +1 fully left; `throttle_axis` and `brake_axis` must read +1 released and -1 fully pressed. Rebuild after each edit, unless the workspace is built with `--symlink-install`.
3. Run:
   ```shell
   ros2 launch longitudinal_sysid_ros trigger_drive_launch.xml map_name:=<map>
   ```
   With `base_system:=false` it runs only teleop and VIO, like the current step, and needs no map.
4. Record a bag:
   ```shell
   ros2 bag record /sensors/core /sensors/imu/raw /state_estimation/odom /basalt/odom /commands/motor/current /commands/motor/brake /tf /tf_static
   ```
5. Tune the maximum between or during drives: the D-pad up and down step `max_current` by 5 A, between `min_current` and 60 A. Or use `rqt_reconfigure`, or:
   ```shell
   ros2 param set /trigger_drive max_current 30.0
   ```
   `max_current` and `max_brake_current` (at most 60 A each) apply at once; `min_current` stays fixed.

A trigger counts as released until it has been seen released once: joy_linux reports 0, half pressed, until the trigger first moves. If the node dies, the VESC driver commands 0 erpm `command_timeout` after the last command; `trigger_drive.yaml` sets that to 0.05 s.

WIP: the recorded data can then be used to identify a longitudinal longitudinal acceleration limits and even a Pacejka model. 

## In simulation

Both methods work with `racecar_version:=SIM`. The sim odometry reports `v_y` at the center of gravity: `on_track_node` handles that automatically for SIM, and `steady_state_from_bag` needs `--vy-at-cog`. The sim publishes no IMU, so also pass `--imu-topic ''`. The sim simulates the Pacejka tires of `config/<racecar_version>/pacejka/<floor>`, so identification in simulation should recover them.

## Plot the tires

```shell
ros2 run lateral_sysid_ros pacejka_visualizer --racecar_version <NUCx> --floor <floor>
```

## Regenerate the LUT only

After editing a `pacejka/<floor>/default.yaml` by hand:

```shell
ros2 run lateral_sysid_ros generate_lut --car <NUCx> --floor <floor>
```
