"""Analog triggers as pedals: the right one for motor current, the left one for brake current."""


class Trigger:
    """How far an analog trigger is pressed beyond its deadzone, from 0 (released, or within the
    deadzone) to 1 (fully pressed).

    The joystick reports a trigger at +1 when released and -1 when fully pressed. joy_linux reports
    an axis as 0 until it first moves, which would read as half pressed: until the trigger has been
    seen released once, it counts as released.
    """

    def __init__(self, axis, deadzone):
        self.axis = axis
        self.deadzone = deadzone
        self.seen_released = False
        self.pressed = 0.0

    def update(self, axes):
        if self.axis >= len(axes):
            self.pressed = 0.0
            return
        value = axes[self.axis]
        if value >= 1.0 - self.deadzone:
            self.seen_released = True
        travel = min(max((1.0 - value) / 2.0, 0.0), 1.0)
        pressed = (travel - self.deadzone) / (1.0 - self.deadzone)
        self.pressed = pressed if self.seen_released and pressed > 0.0 else 0.0


def pedal_command(throttle, brake, min_current, max_current, max_brake_current):
    """Return ('current', A) or ('brake', A) for the pressed fractions of the triggers.

    Any press of the throttle starts at `min_current`, the least current that moves the car, and
    full travel gives `max_current`. The brake goes from 0 to `max_brake_current`, and wins when
    both are pressed. With neither, 0 A of motor current: the car coasts.
    """
    if brake > 0.0:
        return 'brake', brake * max_brake_current
    if throttle > 0.0:
        return 'current', min_current + throttle * (max_current - min_current)
    return 'current', 0.0


class DpadPresses:
    """Presses of a D-pad axis: +1 for a press up (or right), -1 down (or left), 0 otherwise.

    joy_linux reports the axis at +1 or -1 while a direction is held: only the change counts, so
    holding it is one press.
    """

    def __init__(self, axis):
        self.axis = axis
        self.direction = 0

    def update(self, axes):
        value = axes[self.axis] if self.axis < len(axes) else 0.0
        direction = 1 if value > 0.5 else -1 if value < -0.5 else 0
        pressed = direction if direction != self.direction else 0
        self.direction = direction
        return pressed


def stick_to_servo(stick, gain, offset, servo_min, servo_max, scale=1.0):
    """Servo position for a stick at `stick` (-1 fully right, +1 fully left).

    Full stick reaches the servo's full lock on that side, `servo_min` or `servo_max` from
    vesc.yaml, so the whole steering range of the car is used whatever its limits; `scale` reduces
    it. `gain` (steering_angle_to_servo_gain) only gives which way is left.
    """
    stick = min(max(stick, -1.0), 1.0) * scale
    left_lock = servo_max if gain > 0.0 else servo_min
    right_lock = servo_min if gain > 0.0 else servo_max
    lock = left_lock if stick > 0.0 else right_lock
    return offset + abs(stick) * (lock - offset)
