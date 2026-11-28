"""Per-team actuator gate. All times are seconds on the simulation clock."""
import math
from robot_api import MotorCommand, WheelSpeed

STOP = MotorCommand(0, 0)


class ManualInputs(dict):
    """Remember when an input producer actually wrote its latest command."""
    def __init__(self, clock):
        super().__init__()
        self.clock = clock
        self.stamps = {}

    def __setitem__(self, team, command):
        self.stamps[team] = self.clock()
        super().__setitem__(team, command)


class SafetySupervisor:
    def __init__(self, timeout):
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("command_timeout_s must be positive and finite")
        self.timeout = timeout
        self.state = "stopped"
        self.reason = "startup"
        self.expires = timeout
        self.command = STOP

    def transition(self, state, reason, events):
        if (state, reason) != (self.state, self.reason):
            events.append(dict(state=state, reason=reason))
        self.state, self.reason = state, reason

    def fault(self, reason, events):
        if self.state != "fault":
            self.transition("fault", reason, events)
        self.expires = None
        self.command = STOP

    def advance(self, now, events):
        if self.expires is not None and now + 1e-12 >= self.expires:
            self.fault("command_timeout", events)

    def apply(self, action, now, events):
        kind = action[0]
        if kind == "reset":
            self.command, self.expires = STOP, None
            self.transition("stopped", "operator_reset", events)
        elif kind == "round_stop":
            if self.state != "fault":
                self.command, self.expires = STOP, now + self.timeout
                self.transition("stopped", "round_start", events)
        elif kind == "fault":
            self.fault(action[1], events)
        elif kind == "command":
            if self.state == "fault":
                return
            _, mode, left, right, stamp = action
            command = MotorCommand(left, right) if mode == "pwm" else WheelSpeed(left, right)
            if not left and not right and mode == "pwm":
                self.command, self.expires = STOP, None
                self.transition("stopped", "normal_stop", events)
            elif now + 1e-12 >= stamp + self.timeout:
                self.fault("command_timeout", events)
            else:
                self.command, self.expires = command, stamp + self.timeout
                self.transition("active", "command", events)
        else:
            raise ValueError("Unknown safety action")
