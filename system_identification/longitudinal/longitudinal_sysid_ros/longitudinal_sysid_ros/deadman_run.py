"""The run sequence shared by the longitudinal experiments, driven by the autonomous deadman."""


class DeadmanRun:
    """One run: wait for the deadman, hold, drive, stop, done, and again.

    A run starts only on a press made while waiting, after a release seen while waiting: holding
    the button through the end of a run does not start the next one, and neither does a joystick
    timeout, which stops the deadman but is no release.

    Releasing the button while driving stops at once. Releasing it while holding cancels the run,
    as nothing has moved yet. Each experiment decides what to command in each phase.
    """

    def __init__(self, hold_time, drive_time, stop_time):
        self.hold_time = hold_time
        self.drive_time = drive_time
        self.stop_time = stop_time
        self.start = None
        self.stop_start = None
        self.armed = False

    def step(self, now, deadman, released):
        """Return what to command at time `now`: None (waiting), 'hold', 'drive', 'stop' or
        'done'. 'done' is returned once, at the end of each run; then it waits again.

        `deadman`: the button is held and the joystick is fresh. `released`: the joystick is fresh
        and reports the button released.
        """
        if self.start is None:
            if released:
                self.armed = True
            if not (deadman and self.armed):
                return None
            self.start = now
            self.armed = False
        if self.stop_start is None:
            elapsed = now - self.start
            if elapsed < self.hold_time:
                if deadman:
                    return 'hold'
                # the deadman ended before driving: nothing to stop
                self.start = None
                self.armed = released
                return None
            if deadman and elapsed < self.hold_time + self.drive_time:
                return 'drive'
            self.stop_start = now
        if now - self.stop_start < self.stop_time:
            return 'stop'
        self.start = self.stop_start = None
        return 'done'


class DeadmanButton:
    """The deadman as the joystick reports it: held, released, or unknown when the joystick is
    stale."""

    def __init__(self, button, timeout):
        self.button = button
        self.timeout = timeout
        self.last_msg = float('-inf')
        self.held = False

    def update(self, now, buttons):
        """A joystick message arrived at `now` with these `buttons`."""
        self.held = self.button < len(buttons) and buttons[self.button] == 1
        self.last_msg = now

    def state(self, now):
        """Return (deadman, released), as `DeadmanRun.step` takes them."""
        fresh = now - self.last_msg <= self.timeout
        return fresh and self.held, fresh and not self.held
