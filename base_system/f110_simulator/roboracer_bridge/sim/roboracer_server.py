"""
RoboRacer sim server for a ROS bridge.

Request:
    - [0, steer_rad, speed_mps, 0]: step one control interval
    - [1, x, y, yaw]              : manually place the car somewhere
    - [2, 0, 0, 0]                : only the reply (the car stands still)
    - [3, x, y, yaw]              : place the car at its start, where the viewer's Restart puts it too

Poses are of the chassis centre. With the 3D viewer on, a car placed (or restarted) from its page is
placed before any request, and while the page is paused, step requests leave the car where it is
(the rest of the stack runs on).

Reply:
    - x, y, z, qw, qx, qy, qz     : car pose
    - vx, vy, vz                  : map frame velocity
    - wx, wy, wz                  : body frame angular velocity
    - steer                       : steering angle [rad]
    - collision, done             : whether the car has crashed. crash => done = 1
    - ranges...                   : lidar scan [m]
"""

import os
import sys
import json
from pathlib import Path
import numpy as np
import yaml

# Only the protocol may write to stdout (the pipe to the bridge): keep the real stdout
# as `out` for reply(), and send everything else (prints, JAX/MuJoCo logs) to stderr.
out = os.fdopen(os.dup(1), "wb", buffering=0)
os.dup2(2, 1)
sys.stdout = sys.stderr

from roboracer_sim.config import ActionConfig, EpisodeConfig, LidarConfig, VehicleConfig  # noqa: E402
from roboracer_sim import EnvConfig, TrackConfig, make  # noqa: E402
from roboracer_sim.model import resolve_model_ids  # noqa: E402
from roboracer_sim.tracks.loader import load_track  # noqa: E402

from sim_car import SimCar, peak_grip, vehicle_config, with_grip  # noqa: E402


STATE_SIZE = 16
STEP, PLACE, STATE, START = 0, 1, 2, 3
FLOAT32 = np.dtype("<f4")

# next to sim/ in the source tree and in the installed share/roboracer_bridge
TRACK_CONFIG = Path(__file__).resolve().parent.parent / "config" / "track.yaml"

map_name = sys.argv[1]
car = json.loads(sys.argv[2])  # car_model.yaml
# The bridge's settings, so both sides agree: control interval [s], lidar beams, fov [rad] and
# range [m], and the 3D browser viewer's port (0: off)
settings = json.loads(sys.argv[3])
TIMESTEP, BEAMS, FOV, RANGE = (settings[key] for key in ("timestep", "beams", "fov", "range"))
viewer_port = settings["viewer_port"]
track = load_track(Path(os.environ["MAPS_DIR"]) / map_name / "roboracer" / map_name)

# The sim steps whole physics steps: the control interval must be a multiple of one
decimation = TIMESTEP / VehicleConfig().physics_timestep
if decimation < 1 or abs(decimation - round(decimation)) > 1e-6:
    sys.exit(f"control interval {TIMESTEP} s is not a multiple of the sim's {VehicleConfig().physics_timestep} s step")
vehicle = vehicle_config(car, control_decimation=round(decimation))
env = make(
    EnvConfig(
        track=TrackConfig(track=with_grip(track, peak_grip(car))),
        vehicle=vehicle,
        action=ActionConfig(mode="physical"),
        # a terrain rise of over half a wall is a wall: striking it is a collision
        episode=EpisodeConfig(duration_seconds=1e6,
                              wall_height=yaml.safe_load(TRACK_CONFIG.read_text())["wall_height"] / 2),
        lidar=LidarConfig(
            enabled=True,
            num_beams=BEAMS,
            fov=FOV,
            max_range=RANGE,
            # chassis origin: midway between the axles, at axle height (base_link: rear axle, on the ground)
            mount_x=car["laser_x"] - vehicle.wheelbase / 2,
            mount_z=car["laser_z"] - vehicle.wheel_radius,
            # the observation then carries the scan, so a placed car has its scan before it steps
            in_observation=True,
        ),
    )
)

sim = SimCar(env, car)
world = sim.world
# Compile the step now: done on the stack's first drive command instead, it takes seconds in which
# the bridge publishes nothing. Then back on the start slot, as if never stepped.
sim.drive(0.0)
world.step([np.zeros(2, np.float32)])
world.reset()
viewer = None
if viewer_port:
    from viewer import Viewer
    viewer = Viewer(env, world, viewer_port)
    print(f"3D viewer: {viewer.url}", file=sys.stderr, flush=True)
steer_index = env.model_mujoco.jnt_qposadr[resolve_model_ids(env.model_mujoco).steering_command_joint]

done = collision = False


def scan_of(observation) -> np.ndarray:
    """The scan at the end of an observation (in_observation), there in fractions of RANGE."""
    return np.asarray(observation, np.float32)[-BEAMS:] * RANGE


def place(pose) -> None:
    global scan, done, collision
    scan = scan_of(world.place(0, *pose))
    done = collision = False


def reply() -> None:
    data = world.states[0].data
    qpos, qvel = np.asarray(data.qpos), np.asarray(data.qvel)
    flags = [qpos[steer_index], float(collision), float(done)]
    out.write(np.concatenate((qpos[:7], qvel[:6], flags, scan)).astype(FLOAT32).tobytes())


scan = scan_of(world.observations[0])  # the car on its slot (SimCar reset the world)


def read_request() -> np.ndarray | None:
    raw = sys.stdin.buffer.read(4 * FLOAT32.itemsize)
    if len(raw) < 4 * FLOAT32.itemsize:
        return None  # the bridge closed the pipe
    return np.frombuffer(raw, FLOAT32)


reply()
while (request := read_request()) is not None:
    command, a, b, c = request.tolist()
    if viewer and (pose := viewer.requested_place()) is not None:
        place(pose)
        viewer.placed(pose[2])
    if command in (PLACE, START):
        place((a, b, c))
        if viewer and command == START:
            viewer.start = (a, b, c)
        if viewer:
            viewer.placed()
    elif command == STEP and not done and not (viewer and viewer.paused()):
        action = np.array([a, b], np.float32)
        sim.drive(b)
        result = world.step([action])[0]
        scan = np.asarray(result.info.lidar_scan, np.float32)
        collision, done = bool(result.info.collision), result.done
        if viewer:
            viewer.publish(action, result)
    reply()
