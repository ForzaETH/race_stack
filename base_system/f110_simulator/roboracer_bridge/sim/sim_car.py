"""
ForzaETH car_model.yaml in the Roboracer simulation (as best as possible with the current level
the sim allows).

The RoboRacer sim's VehicleConfig only covers geometry and limits: VehicleConfig does not have
mass, CoM, inertia, and motor strength. Those come from the vehicle.xml, so we change the
MuJoCo model the sim build from it.

Every parameter comes from our car_model.yaml files; anything null or not modelled is printed
as a warning.
"""

import dataclasses
import sys
import mujoco
import numpy as np
from roboracer_sim.multi import MultiCarWorld
from roboracer_sim.config import VehicleConfig

CHASSIS = "chassis"
# The sim's corners: wheel_{corner}, on the suspension joint wheel_{corner}_suspension
AXLES = {"front": ("fl", "fr"), "rear": ("bl", "br")}
# One speed servo per wheel, with the same speed target: target_speed_{fl, fr, bl, br}
MOTORS = "target_speed"
# The joint the steering servo turns; equality constraints turn the front wheels from it (Ackermann)
STEERING = "steering_command"
STEERED_WHEELS = ("wheel_fl_steering", "wheel_fr_steering")

# The Roboracer Sim cannot model the following. We display it as a warning
NOT_MODELLED = [
    "tyres: one friction coefficient (the Pacejka peak, axle-load weighted), "
    "no separate front/rear tyres, no shape of the curve past the peak (B, E)",
    "drivetrain: four wheel speed servos, no differential (cornering wheels fight a little)",
    "speed controller: proportional only, no integral term like the VESC's speed PID, so rolling "
    "resistance leaves the car a few % under the commanded speed",
]


def peak_grip(car: dict) -> float:
    """
    Cannot use full Pacejka, just use the peak for the tire friction coefficient in the sim.
    Front and rear cannot be separated, so the coefficient is weighted by the axle load.
    """
    def peak(C, D):  # max of D sin(C atan(x))
        return D * (1.0 if C >= 1.0 else np.sin(C * np.pi / 2))
    front, rear = peak(car["Cf"], car["Df"]), peak(car["Cr"], car["Dr"])
    return car["friction_coeff"] * (front * car["lr"] + rear * car["lf"]) / (car["lf"] + car["lr"])


def with_grip(track, mu: float):
    """Assume the entire driveable surface has friction mu (single type of surface)"""
    return dataclasses.replace(track, surfaces=tuple(
        s if s.off_track else dataclasses.replace(s, traction_scale=mu) for s in track.surfaces))


def about(point, pos, masses, tensors) -> np.ndarray:
    """Inertia tensor about point of bodies with CoM positions pos and own tensors (parallel axis)."""
    d = pos - point
    shift = masses[:, None, None] * ((d ** 2).sum(axis=-1)[:, None, None] * np.eye(3)
                                     - d[:, :, None] * d[:, None, :])
    return (tensors + shift).sum(axis=0)


class SimCar:
    """
    The Roboracer sim world with our car in it (taking parameters from the car_model.yaml): mass m,
    CoM (lf + h_cg), inertia (Iz, and Ix, Iy where measured), its steering (tau_steer,
    max_steering_velocity) and its speed controller (speed gains, a_max, a_min).
    """

    def __init__(self, env, car: dict):
        self.car = car
        # the track surfaces' rolling resistance, for warn(): we have no value of our own yet
        self.rolling_resistance = sorted({s.rolling_resistance for s in env.track_spec.surfaces if not s.off_track})
        # The sim's rolling resistance force is mass * g * coefficient with the mass of its own car,
        # set before the world compiles the step. A private attribute: the sim has no setter for it
        env._vehicle_mass = car["m"]
        self.world = MultiCarWorld([env])
        model = self.world.model

        # Modify the sim car
        self.chassis = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, CHASSIS)
        self.motors = [i for i in range(model.nu)
                       if (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, i) or "").startswith(MOTORS)]
        if self.chassis < 0 or len(self.motors) != 4:
            raise RuntimeError(f"the sim's car has no '{CHASSIS}' body or no four '{MOTORS}*' actuators")
        joint = model.body_jntadr[self.chassis]
        if model.jnt_type[joint] != mujoco.mjtJoint.mjJNT_FREE:
            raise RuntimeError(f"the sim's '{CHASSIS}' is not a free body")
        self.free_dof = model.jnt_dofadr[joint]

        # a_max, a_min and the speed gains are accelerations of the whole car. Accelerating it also spins
        # up its wheels and drivetrain (the sim's armature on the wheel joints): at the ground that is
        # extra mass I / r^2, with r the motors' gear (the wheel radius).
        self.inertial_mass = car["m"] + sum(self.spin_inertia(i) / model.actuator_gear[i, 0] ** 2
                                            for i in self.motors)
        # And the drive pushes against rolling resistance [N] and drivetrain friction (the sim's damping
        # on the wheel joints) [N per m/s], which braking gets for free
        if len(self.rolling_resistance) != 1:
            raise RuntimeError(f"the track has several rolling resistances {self.rolling_resistance}")
        self.rolling_force = (self.rolling_resistance[0] * env.config.vehicle.rolling_resistance_scale
                              * car["m"] * 9.81)
        self.friction_per_speed = sum(
            model.dof_damping[model.jnt_dofadr[model.actuator_trnid[i, 0]]] / model.actuator_gear[i, 0] ** 2
            for i in self.motors)

        # Speed loop gain per wheel [N per m/s, a ground force since gear = wheel radius]: ours from
        # speed_gain_acc / speed_gain_dec [1/s], the sim's own where those are null
        self.sim_kv = float(model.actuator_gainprm[self.motors[0], 0])
        self.kv_acc, self.kv_dec = (
            self.sim_kv if car[key] is None else self.inertial_mass * car[key] / 4
            for key in ("speed_gain_acc", "speed_gain_dec"))

        self.set_steering()
        com = self.set_mass_and_inertia()
        # Recompute what MuJoCo derives from mass and inertia
        mujoco.mj_setConst(model, self.world.data)
        self.world.reset()
        self.check(com)

        self.drive(0.0)
        self.warn()

    def set_steering(self) -> None:
        """
        Our steering model, a first order lag with a rate limit:
            d(angle)/dt = clip((command - angle) / tau_steer, -max_steering_velocity, max_steering_velocity)
        The sim's position servo pushes with kp (command - angle), at most F, against a damper c on the
        steering: with the steering's small inertia, it turns at clip(kp (command - angle), -F, F) / c.
        That is our model with c = kp tau_steer and F = c max_steering_velocity.
        The damper sits on the joint, not in the servo, whose force limit would clip it too. MuJoCo
        integrates joint damping implicitly, so it stays stable where a stiffer kp would not.
        """
        model, car = self.world.model, self.car

        def joint(name):
            index = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
            if index < 0:
                raise RuntimeError(f"the sim's car has no '{name}' joint")
            return index

        steering = joint(STEERING)
        servos = [i for i in range(model.nu) if model.actuator_trntype[i] == mujoco.mjtTrn.mjTRN_JOINT
                  and model.actuator_trnid[i, 0] == steering]
        if len(servos) != 1:
            raise RuntimeError(f"the sim's car has no single servo on '{STEERING}'")
        servo = servos[0]
        kp = model.actuator_gainprm[servo, 0]
        if model.actuator_biasprm[servo, 1] != -kp or model.actuator_biasprm[servo, 2] != 0:
            raise RuntimeError("the sim's steering servo is no longer a plain position servo")
        if model.opt.integrator == mujoco.mjtIntegrator.mjINT_RK4:
            raise RuntimeError("the sim integrates with RK4, which does not take joint damping implicitly")

        damping = kp * car["tau_steer"]
        # The front wheels' own steering joints turn about as much as the command joint, their damping adds
        wheels = sum(model.dof_damping[model.jnt_dofadr[joint(name)]] for name in STEERED_WHEELS)
        model.dof_damping[model.jnt_dofadr[steering]] = damping - wheels
        model.actuator_forcelimited[servo] = 1
        model.actuator_forcerange[servo] = np.array([-1.0, 1.0]) * damping * car["max_steering_velocity"]

    def set_mass_and_inertia(self) -> np.ndarray:
        """Returns the car's CoM in the chassis frame, for check()."""
        model, car = self.world.model, self.car

        # Every body attached to the chassis
        parts = np.nonzero((model.body_rootid == self.chassis) & (np.arange(model.nbody) != self.chassis))[0]

        # In the chassis frame, with the car standing on the ground (reset places it)
        self.world.reset()
        pos, tensors = self.bodies_in_chassis_frame(parts)
        height = self.world.data.xpos[self.chassis][2] - self.ground_height(self.world.data.xpos[self.chassis])
        parts_mass = model.body_mass[parts]

        # Compute center of mass
        com = np.array([(car["lf"] + car["lr"]) / 2 - car["lf"], 0.0, car["h_cg"] - height])

        # Modify the chassis mass to fit the measured mass
        chassis_mass = car["m"] - parts_mass.sum()
        model.body_mass[self.chassis] = chassis_mass

        # Solve for position of the chassis such that the overall CoM lands where it was measured
        model.body_ipos[self.chassis] = (car["m"] * com - parts_mass @ pos) / chassis_mass

        # The whole car's inertia about its CoM = the chassis' own + everything else: the parts, and the
        # chassis mass sitting away from the CoM (parallel axis). Solve for the chassis' own.
        rest = (about(com, pos, parts_mass, tensors)
                + about(com, model.body_ipos[self.chassis][None], np.array([chassis_mass]), np.zeros((1, 3, 3))))
        chassis = self.bodies_in_chassis_frame([self.chassis])[1][0]  # the sim's chassis
        # Yaw: the sim's chassis scaled as a whole, so axes we have no value for keep its proportions
        chassis_yaw = car["Iz"] - rest[2, 2]
        if chassis_yaw <= 0:
            raise ValueError(f"Iz {car['Iz']} is less than the wheels and suspension alone have")
        chassis *= chassis_yaw / chassis[2, 2]
        # Roll and pitch where measured
        for axis, key in enumerate(("Ix", "Iy")):
            if car[key] is not None:
                chassis[axis, axis] = car[key] - rest[axis, axis]

        # MuJoCo keeps a body's inertia as principal moments in a rotated frame (body_iquat)
        moments, axes = np.linalg.eigh(chassis)
        # A rigid body needs positive moments, each at most the sum of the other two
        if moments.min() <= 0 or 2 * moments.max() > moments.sum():
            raise ValueError(
                f"no rigid chassis gives the whole car Ix {car['Ix']}, Iy {car['Iy']}, Iz {car['Iz']} with the "
                f"sim's wheels and suspension (their masses and positions are the sim's): the chassis would "
                f"need principal moments {moments}, but each must be positive and at most the sum of the "
                f"other two")
        if np.linalg.det(axes) < 0:
            axes[:, 0] *= -1  # a rotation, not a reflection
        model.body_inertia[self.chassis] = moments
        mujoco.mju_mat2Quat(model.body_iquat[self.chassis], axes.flatten())
        return com

    def bodies_in_chassis_frame(self, bodies):
        """CoM positions and inertia tensors (about each body's CoM) of bodies in the chassis frame, as
        the car stands now."""
        data = self.world.data
        rotation = data.xmat[self.chassis].reshape(3, 3)  # chassis frame -> world
        pos = (data.xipos[bodies] - data.xpos[self.chassis]) @ rotation
        tensors = []
        for body in bodies:
            # body's inertia frame -> chassis frame: MuJoCo stores inertia as principal moments in a
            # rotated frame (body_iquat)
            r = rotation.T @ data.ximat[body].reshape(3, 3)
            tensors.append(r @ np.diag(self.world.model.body_inertia[body]) @ r.T)
        return pos, np.array(tensors)

    def sim_parts(self) -> list[str]:
        """The sim's own suspension and wheels, as its compiled model has them, for warn()."""
        model = self.world.model

        def find(kind, name):
            index = mujoco.mj_name2id(model, kind, name)
            if index < 0:
                raise RuntimeError(f"the sim's car has no '{name}'")
            return index

        def per_axle(corners, describe):  # one value per axle, or per wheel where the sides differ
            values = [describe(corner) for corner in corners]
            return values[0] if len(set(values)) == 1 else " / ".join(values)

        def spring(corner):
            joint = find(mujoco.mjtObj.mjOBJ_JOINT, f"wheel_{corner}_suspension")
            low, high = model.jnt_range[joint] * 1e3
            return (f"stiffness {model.jnt_stiffness[joint]:.0f} N/m, damping "
                    f"{model.dof_damping[model.jnt_dofadr[joint]]:.1f} N s/m, travel {low:.0f} to {high:+.0f} mm")

        def wheel(corner):
            body = find(mujoco.mjtObj.mjOBJ_BODY, f"wheel_{corner}")
            joint = model.body_jntadr[body]  # the wheel's spin joint
            return (f"{model.body_mass[body]:.3f} kg, spin inertia {self.wheel_inertia(joint):.2e} kg m^2 "
                    f"+ drivetrain {model.dof_armature[model.jnt_dofadr[joint]]:.2e} kg m^2")

        parts = (model.body_rootid == self.chassis) & (np.arange(model.nbody) != self.chassis)
        return ([f"suspension, using the sim's per wheel: {axle} {per_axle(corners, spring)}"
                 for axle, corners in AXLES.items()]
                + [f"mass in the wheels and suspension, using the sim's {model.body_mass[parts].sum():.3f} kg of "
                   f"m (the chassis gets the rest), each wheel {per_axle(AXLES['front'] + AXLES['rear'], wheel)}",
                   f"wheel and drivetrain inertia, using the sim's: accelerating the car spins them up like "
                   f"{self.inertial_mass - self.car['m']:.3f} kg more mass (a_max, a_min, speed gains include it)",
                   f"drivetrain friction, using the sim's wheel joint damping: {self.friction_per_speed:.3f} N per m/s "
                   f"(a_max and a_min include it, coasting slows down by it)"])

    def wheel_inertia(self, joint) -> float:
        """Inertia of a wheel about its spin joint [kg m^2]."""
        model = self.world.model
        body = model.jnt_bodyid[joint]
        frame = np.zeros(9)
        mujoco.mju_quat2Mat(frame, model.body_iquat[body])  # the body's principal axes
        frame = frame.reshape(3, 3)
        axis = model.jnt_axis[joint]
        return float(axis @ frame @ np.diag(model.body_inertia[body]) @ frame.T @ axis)

    def spin_inertia(self, motor) -> float:
        """What a drive motor spins up [kg m^2]: its wheel, and the drivetrain (the joint's armature)."""
        model = self.world.model
        joint = model.actuator_trnid[motor, 0]
        return self.wheel_inertia(joint) + float(model.dof_armature[model.jnt_dofadr[joint]])

    def ground_height(self, point):
        """Height of the track under point: a ray straight down against the terrain heightfield only
        (a general ray would hit the car itself)."""
        model = self.world.model
        terrain = int(np.nonzero(model.geom_type == mujoco.mjtGeom.mjGEOM_HFIELD)[0][0])
        start = np.array([point[0], point[1], point[2] + 1.0])
        return start[2] - mujoco.mj_rayHfield(model, self.world.data, terrain, start, np.array([0.0, 0.0, -1.0]))

    def check(self, com):
        """Measure the whole car as the sim now has it; raise if it is not the car asked for."""
        model, data, car = self.world.model, self.world.data, self.car
        mujoco.mj_forward(model, data)
        bodies = np.nonzero(model.body_rootid == self.chassis)[0]
        pos, tensors = self.bodies_in_chassis_frame(bodies)
        masses = model.body_mass[bodies]
        mass = masses.sum()
        centre = masses @ pos / mass
        inertia = np.diag(about(centre, pos, masses, tensors))
        self.inertia = dict(zip(("Ix", "Iy", "Iz"), inertia))  # for warn(): what the sim has for null ones
        height = data.subtree_com[self.chassis][2] - self.ground_height(data.subtree_com[self.chassis])
        measured = {"m": mass, "CoM x": centre[0], "CoM y": centre[1], "h_cg": height, **self.inertia}
        wanted = {"m": car["m"], "CoM x": com[0], "CoM y": 0.0, "h_cg": car["h_cg"], "Iz": car["Iz"],
                  **{key: car[key] for key in ("Ix", "Iy") if car[key] is not None}}
        # mass and inertias to 0.1 %, lengths to 1 mm (the car settles on its suspension)
        relative = {"m", "Ix", "Iy", "Iz"}
        wrong = [f"{k} {measured[k]:.5f} (wanted {wanted[k]:.5f})" for k in wanted
                 if abs(measured[k] - wanted[k]) > (1e-3 * abs(wanted[k]) if k in relative else 1e-3)]
        if wrong:
            raise RuntimeError("the sim's car does not match car_model.yaml: " + ", ".join(wrong))

    def drive(self, speed: float) -> None:
        """
        Call before each step with the commanded speed. Like the car's speed controller: speeding up
        (speed_gain_acc, at most a_max) or slowing down (speed_gain_dec, at most -a_min), whichever
        way the car rolls. The limits are net accelerations of the car on the track, as measured on it:
        the force also spins up the wheels and drivetrain, and pushes against rolling resistance and
        drivetrain friction.
        """
        model, car = self.world.model, self.car
        forward = self.forward_speed()
        # standing still: the commanded direction; on a slope, the first 10 ms of rolling corrects it
        direction = np.sign(forward) if abs(forward) > 1e-3 else (np.sign(speed) or 1.0)
        kv = self.kv_acc if (speed - forward) * direction > 0 else self.kv_dec
        # per wheel [N]
        losses = self.rolling_force + self.friction_per_speed * abs(forward)
        drive = (self.inertial_mass * car["a_max"] + losses) / 4
        brake = max(0.0, self.inertial_mass * -car["a_min"] - losses) / 4
        # positive force pushes forward: braking while rolling backward pushes forward
        limits = [-brake, drive] if direction > 0 else [-drive, brake]
        for i in self.motors:
            model.actuator_gainprm[i, 0], model.actuator_biasprm[i, 2] = kv, -kv  # force = kv (target - speed)
            model.actuator_forcerange[i] = limits

    def forward_speed(self) -> float:
        """Speed along the car's heading [m/s], negative when reversing."""
        data = self.world.data
        return float(data.xmat[self.chassis].reshape(3, 3)[:, 0] @ data.qvel[self.free_dof:self.free_dof + 3])

    def warn(self) -> None:
        """At every start: what in the simulated car is not from car_model.yaml."""
        default = VehicleConfig()
        sim_gain = f"{4 * self.sim_kv / self.inertial_mass:.2f} 1/s ({self.sim_kv:g} N per m/s per wheel)"
        not_measured = [f"{key}: null, using the sim's {value}" for key, value in (
            ("track_width_m", f"{default.track_width} m"),
            ("wheel_radius_m", f"{default.wheel_radius} m"),
            ("speed_gain_acc", sim_gain),
            ("speed_gain_dec", sim_gain),
            ("Ix", f"chassis scaled with Iz: {self.inertia['Ix']:.5f} kg m^2"),
            ("Iy", f"chassis scaled with Iz: {self.inertia['Iy']:.5f} kg m^2"),
        ) if self.car[key] is None]
        lines = ([f"not measured in car_model.yaml: {line}" for line in not_measured]
                 + [f"not measured: rolling resistance, using the sim's track surface "
                    f"{', '.join(map(str, self.rolling_resistance))} (x m g)"]
                 + [f"not measured: {line}" for line in self.sim_parts()]
                 + [f"not modelled: {line}" for line in NOT_MODELLED])
        yellow, reset = "\033[33m", "\033[0m"
        print(yellow + "WARNING: the simulated car differs from car_model.yaml:\n  " + "\n  ".join(lines) + reset,
              file=sys.stderr, flush=True)


def vehicle_config(car: dict, **sim_settings) -> VehicleConfig:
    """The sim's VehicleConfig for the car"""
    default = VehicleConfig()
    return VehicleConfig(
        wheelbase=car["lf"] + car["lr"],
        track_width=car["track_width_m"] if car["track_width_m"] is not None else default.track_width,
        wheel_radius=car["wheel_radius_m"] if car["wheel_radius_m"] is not None else default.wheel_radius,
        steering_limit=car["max_steering_angle"],
        minimum_target_speed=car["v_min"],
        maximum_target_speed=car["v_max"],
        **sim_settings,
    )
