from longitudinal_sysid_ros.triggers import DpadPresses, pedal_command, stick_to_servo, Trigger


def axes(value, axis=5):
    return [0.0] * axis + [value]


def test_a_trigger_reads_0_released_and_1_fully_pressed():
    trigger = Trigger(axis=5, deadzone=0.0)
    trigger.update(axes(1.0))
    assert trigger.pressed == 0.0
    trigger.update(axes(0.0))
    assert trigger.pressed == 0.5
    trigger.update(axes(-1.0))
    assert trigger.pressed == 1.0


def test_an_untouched_trigger_is_released_until_seen_released():
    # joy_linux reports 0 until the axis first moves: that would read as half pressed
    trigger = Trigger(axis=5, deadzone=0.05)
    trigger.update(axes(0.0))
    assert trigger.pressed == 0.0
    trigger.update(axes(-1.0))
    assert trigger.pressed == 0.0
    trigger.update(axes(0.99))
    trigger.update(axes(-1.0))
    assert trigger.pressed == 1.0


def test_the_deadzone_ignores_a_light_touch_and_the_rest_spans_0_to_1():
    trigger = Trigger(axis=5, deadzone=0.25)
    trigger.update(axes(1.0))
    trigger.update(axes(0.625))  # 18.75 % of the travel
    assert trigger.pressed == 0.0
    trigger.update(axes(0.0))  # 50 % of the travel: a third of the way past the deadzone
    assert abs(trigger.pressed - 1 / 3) < 1e-9
    trigger.update(axes(-1.0))
    assert trigger.pressed == 1.0


def test_a_missing_axis_reads_released():
    trigger = Trigger(axis=5, deadzone=0.05)
    trigger.update(axes(1.0))
    trigger.update([-1.0] * 3)
    assert trigger.pressed == 0.0


def test_the_throttle_goes_from_min_current_to_max_current():
    assert pedal_command(0.001, 0.0, 10.0, 30.0, 40.0)[1] == 10.0 + 0.001 * 20.0
    assert pedal_command(0.5, 0.0, 10.0, 30.0, 40.0) == ('current', 20.0)
    assert pedal_command(1.0, 0.0, 10.0, 30.0, 40.0) == ('current', 30.0)


def test_neither_trigger_coasts():
    assert pedal_command(0.0, 0.0, 10.0, 30.0, 40.0) == ('current', 0.0)


def test_the_brake_goes_from_0_and_wins():
    assert pedal_command(1.0, 0.5, 10.0, 30.0, 40.0) == ('brake', 20.0)
    assert pedal_command(0.0, 1.0, 10.0, 30.0, 40.0) == ('brake', 40.0)


def test_a_dpad_press_counts_once_while_held():
    dpad = DpadPresses(axis=7)
    assert dpad.update([0.0] * 8) == 0
    assert dpad.update([0.0] * 7 + [1.0]) == 1
    assert dpad.update([0.0] * 7 + [1.0]) == 0
    assert dpad.update([0.0] * 8) == 0
    assert dpad.update([0.0] * 7 + [-1.0]) == -1
    assert dpad.update([0.0] * 7 + [1.0]) == 1  # straight from down to up
    assert dpad.update([0.0] * 3) == 0  # missing axis: released


def test_full_stick_reaches_full_lock_on_each_side():
    # NUC5: offset 0.57, servo 0.15..0.85, gain > 0: left is servo_max
    assert stick_to_servo(0.0, 1.131, 0.57, 0.15, 0.85) == 0.57
    assert abs(stick_to_servo(1.0, 1.131, 0.57, 0.15, 0.85) - 0.85) < 1e-9
    assert abs(stick_to_servo(-1.0, 1.131, 0.57, 0.15, 0.85) - 0.15) < 1e-9
    assert abs(stick_to_servo(0.5, 1.131, 0.57, 0.15, 0.85) - 0.71) < 1e-9
    assert abs(stick_to_servo(2.0, 1.131, 0.57, 0.15, 0.85) - 0.85) < 1e-9  # clipped


def test_a_negative_gain_puts_left_on_servo_min():
    assert abs(stick_to_servo(1.0, -1.1, 0.445, 0.15, 0.85) - 0.15) < 1e-9
    assert abs(stick_to_servo(-1.0, -1.1, 0.445, 0.15, 0.85) - 0.85) < 1e-9


def test_scale_reduces_the_range():
    assert abs(stick_to_servo(1.0, 1.131, 0.57, 0.15, 0.85, scale=0.5) - 0.71) < 1e-9
