# Docker Structure and Guidelines
**Note:** Currently only installation via docker has been tested and is supported.

## Clone Repo
Be aware to clone the ROS 2 branch!
```bash
git clone -b ros2-humble --recurse-submodules git@github.com:ForzaETH/race_stack.git 
cd race_stack
```

## Structure
The docker image is defined with the [Dockerfile](../.devcontainer/Dockerfile).


**NOTE**: it is suggested to set a static IP for the robot with the ROS_HOSTNAME environment variable, so that the IP of the robot is always the same, as from [networking structure](../stack_master/checklists/networking.md).
Setting up a static ip at this moment will allow you to set extra computers (that can ping such IP) to listen to the ROS messags on the robot, enabling fast and quick development. 


## Build
**Note**: docker is assumed to be installed and runnable without sudo (e.g. on Linux see [Post-Installation steps](https://docs.docker.com/engine/install/linux-postinstall/)).
The build process is managed by the Makefile. The command `default_setup` creates a .env file (`export_env`) before it builds the container (`build`). The workspace (`build`, `install`, `log`) lives in a per-user Docker volume (`race_stack_ws_<USER>`) rather than on the host. `export_env` also detects the platform (x86, Apple ARM or Jetson) and writes it to `.env` (`PLATFORM`, plus `BASE_IMAGE` and `DOCKER_RUNTIME=nvidia` on a Jetson), so a single `race_stack` service builds the right image on every machine. Run `make export_env` again if you move the repository to a different machine. 

`export_env` asks whether the machine uses VIO (`USE_VIO`, default `false`). With `USE_VIO=true` the image additionally builds librealsense, the `realsense2_camera` ROS wrapper and `basalt_ros`, and the launch files start the RealSense D455 camera (with the sensors in `teleop_launch.xml`) and Basalt VIO (in `state_estimation_launch.xml`). With `false` all of this is skipped. Changing the value requires `make build` again.

```bash
make default_setup
```

## RealSense host setup (VIO only)

udev runs on the host, not in the container, so the RealSense permission rules
must be installed on the host even though librealsense itself lives inside the
image. Do this once per machine that has a RealSense attached:

```bash
# 1. librealsense's own USB rules (grants plugdev access to the UVC interfaces)
sudo curl -fsSL -o /etc/udev/rules.d/99-realsense-libusb.rules \
  https://raw.githubusercontent.com/IntelRealSense/librealsense/master/config/99-realsense-libusb.rules

# 2. IIO rules for cameras whose IMU is exposed via the kernel HID-SENSOR
#    framework (D436, D455). Not needed for D435i, which routes the IMU over
#    UVC, but harmless to install either way.
#    GROUP/MODE only cover the /dev/iio:device* node; the sysfs attributes
#    librealsense writes (sampling_frequency, hysteresis, scan_elements, buffer,
#    ...) stay root:root unless the RUN chgrp's them too.
#    Uses group video, which the container user already has via group_add.
echo 'SUBSYSTEM=="iio", KERNEL=="iio:device*", ATTR{name}=="gyro_3d|accel_3d", GROUP="video", MODE="0660", RUN+="/bin/sh -c '"'"'cd /sys%p && chgrp -R video in_* current_timestamp_clock scan_elements buffer buffer0 trigger && chmod -R g+w in_* current_timestamp_clock scan_elements buffer buffer0 trigger'"'"'"' \
  | sudo tee /etc/udev/rules.d/88-realsense-iio.rules

# 3. Keep the kernel from autosuspending the camera: it drops off the bus and
#    often comes back on USB 2 (Device disconnected / DQBUF failed with ENODEV)
echo 'ACTION=="add", SUBSYSTEM=="usb", ATTR{idVendor}=="8086", ATTR{power/control}="on"' \
  | sudo tee /etc/udev/rules.d/90-realsense-no-autosuspend.rules

# 4. Reload and replug the camera
sudo udevadm control --reload-rules && sudo udevadm trigger
```

Check after replugging:

```bash
ls -la /dev/iio*                                           # crw-rw---- root video
ls -la /sys/bus/iio/devices/iio:device*/ | grep -E "in_"   # root video, rw-rw-r--
cat /sys/bus/usb/devices/*/power/control                   # on for the RealSense
```

Set `CAMERA_MODEL` (`d435`, `d436` or `d455`) in `.env` and recreate the
container. It selects `stack_master/config/camera/<model>_config.yaml` and the
VIO calibration; when unset, `docker-compose.yaml` defaults it to `d436`, so
D435 users must set `CAMERA_MODEL=d435`.

Plug the camera into a USB 3 port (blue). librealsense will open depth/RGB/IR
streams on USB 2, but isochronous bandwidth reservation for multiple streams
usually fails (`Frames didn't arrived within 5 seconds`), so VIO won't work.
Check with `lsusb -t` — the RealSense line should show `5000M` or `10000M`,
not `480M`. In the container, where `lsusb` is not installed:
`for d in /sys/bus/usb/devices/*; do [ "$(cat $d/idVendor 2>/dev/null)" = 8086 ] && echo "$(basename $d) $(cat $d/speed)Mbps"; done`.
If the camera keeps re-enumerating or falls back to USB 2 on one port, try
another USB 3 port: on BEE1 one port was unstable while another held 5000M.

## How to use (VSCode devcontainer)

**Open the devcontainer**
**Note** this step must be done strictly after the completion of build step, as otherwise the permission file mounted in the devcontainer might be wrong.
Open the devcontainer on the car, first by opening up VSCode, then connecting to the car with the remote connection button to the bottom left (Connect to Host...), then open the race stack folder, and reopen in the devcontainer. On your laptop you can directly click reopen in devcontainer.


Once in the devcontainer, open a terminal and export the `DISPLAY` variable number. For example:
```bash
export DISPLAY=localhost:10.0
```

You can now enjoy a terminal with GUI forwarding! If you need multiple GUI applications, make sure to export the `DISPLAY` variable in each terminal you want to use GUI applications in.

## How to use (docker container)
**Set up X forwarding and launch the container**
Launching the stack also launches a remote-novnc container from [here](https://github.com/ETH-PBL/remote-novnc). This can be used as a display in your browser under `http://localhost:21800`.This is usefull when you use an arm machine (such as a macbook). If you work with a car or another remote make sure to ssh with port forwarding: `ssh -L SOME_PORT:127.0.0.1:21800`. Then you can navigate to `http://localhost:SOME_PORT` in your browser to use the display of the car.


Otherwise you can run the additional setup script that sets up the xauth file for the container. The launch command does this automatically. To launch the container you can then run:

```bash
cd <race_stack folder>
make launch
```
This spins up the container and runs some post installation steps. This is only done the first time and the next time the script will detect the correct container and restarts it. After the post installation finished you can run `make launch` again to attach a terminal to the container.

## How to use GUI applications with the container
To have more information on how to use GUI applications with remote containers, without using noVNC, please refer to the [GUI applications documentation](./README_GUI.md).

---
[Go back to the main README](../README.md)

### To manually install dependencies (should not be necessary if you build in docker):
```bash
# general ubuntu packages dependencies
xargs sudo apt-get install -y < ~/ws/src/race_stack/.install_utils/linux_req/linux_req.txt

# ubuntu packages dependencies for sim
xargs sudo apt-get install -y < ~/ws/src/race_stack/.install_utils/linux_req/linux_req_sim.txt

# ubuntu packages dependencies for car
xargs sudo apt-get install -y < ~/ws/src/race_stack/.install_utils/linux_req/linux_req_car.txt

# python dependencies
pip install -r ~/ws/src/race_stack/.install_utils/python_req.txt

# setup f1tenth_gym
source ~/ws/src/race_stack/.install_utils/f110_sim_setup.sh
```
