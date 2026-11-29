"""Nonblocking differential-drive motion. Distances in mm, public angles in degrees."""
import math

from robot_api import EmergencyStop, MotorCommand, WheelSpeed, numeric


FIELDS = {
    "velocity": {"speed", "omega", "duration"},
    "heading": {"speed", "angle", "duration", "turn_speed"},
    "distance": {"distance", "speed", "turn_speed"},
    "rotate_by": {"angle", "turn_speed"},
    "rotate_to": {"angle", "turn_speed"},
    "arc": {"radius", "angle", "speed", "turn_speed"},
    "stop": set(),
}
POSE_ACTIONS = ("pose_segmented", "pose_continuous")
for pose_kind in POSE_ACTIONS:
    FIELDS[pose_kind] = {"x", "y", "angle", "speed", "turn_speed"}

REQUIRED = {"distance": ("distance",), "rotate_by": ("angle",), "rotate_to": ("angle",),
            "arc": ("radius", "angle"), **dict.fromkeys(POSE_ACTIONS, ("x","y"))}
DEFAULTS = dict(speed=200., turn_speed=150., accel=500., angular_accel=240.,
                distance_tolerance=7., angle_tolerance=1.0, heading_kp=3., heading_kd=.28, rate_kp=.22,
                startup_timeout=0.75, no_progress_timeout=1.25,
                pose_jump_mm=100., pose_jump_deg=25., gyro_stop_dps=6., min_turn_dps=18., reacquire_timeout=.45)


def validate_actions(actions):
    """Validate without changing the caller's sequence, including queued future actions."""
    if not isinstance(actions, (list, tuple)) or not actions:
        raise ValueError("Expected a nonempty motion sequence")
    copied = []
    for row in actions:
        if not isinstance(row, dict) or not isinstance(row.get("kind"), str) or row["kind"] not in FIELDS:
            raise ValueError("Unknown motion action")
        kind = row["kind"]
        unknown = set(row) - FIELDS[kind] - {"kind", "timeout", "accel", "angular_accel"}
        if unknown:
            raise ValueError(f"Unknown {kind} fields: {unknown}")
        for name in REQUIRED.get(kind, ()):
            if name not in row:
                raise ValueError(f"{kind} requires {name}")
        for key, value in row.items():
            if key == "kind":
                continue
            if not numeric(value):
                raise ValueError(f"{kind}.{key} must be finite")
            if key in ("timeout", "radius", "accel", "angular_accel", "turn_speed") and value <= 0:
                raise ValueError(f"{kind}.{key} must be positive")
            if key == "duration" and value < 0:
                raise ValueError("duration must be nonnegative")
        if kind == "distance" and row.get("speed", 1.) <= 0:
            raise ValueError("distance speed must be positive; distance sets the direction")
        if kind in POSE_ACTIONS and row.get("speed",1.) <= 0:
            raise ValueError("Navigation speed must be positive")
        if kind == "arc" and row.get("speed", 1.) == 0:
            raise ValueError("arc speed must be nonzero")
        copied.append(dict(row))
    return copied


def _clamp(value, limit):
    return max(-limit, min(limit, value))


def _wrap(angle):
    return math.remainder(angle, 360.)


class MotionController:
    def __init__(self, track_mm, left_limit, right_limit, options=None):
        if not all(numeric(x) and x > 0 for x in (track_mm, left_limit, right_limit)):
            raise ValueError("Track and wheel speed limits must be positive")
        self.track = track_mm
        self.limits = (left_limit, right_limit)
        self.opt = DEFAULTS | (options or {})
        if set(self.opt) != set(DEFAULTS) or not all(numeric(x) and x > 0 for x in self.opt.values()):
            raise ValueError("Unknown or invalid motion option")
        self.actions = []
        self.index = 0
        self.state, self.reason = "idle", ""
        self.progress = self.heading_error = self.v = self.w = 0.
        self.started = self.active = self.navigator = None

    def start(self, actions, now=None):
        sequence = validate_actions(actions)
        if now is not None and not numeric(now):
            raise ValueError("Invalid start time")
        self.actions = sequence
        self.index = 0
        self.state, self.reason = "running", ""
        self._begin(now)

    def _begin(self, now):
        self.navigator = None
        self.started, self.active = now, None
        self.progress = self.heading_error = self.v = self.w = 0.
        self.last_gyro = self.last_nav = self.last_fix = self.origin = None
        self.loss_since = None
        self.fix_count = 0
        self.initial_heading = self.rotation = self.best = 0.
        self.last_progress = now

    def go_to_pose(self, x, y, heading=None, algorithm="segmented", now=None, **options):
        if heading is not None:
            options["angle"] = heading
        self.start([dict(kind="pose_"+algorithm, x=x, y=y, **options)], now)

    def set_velocity(self, v, omega=0., now=None, **options):
        self.start([dict(kind="velocity", speed=v, omega=omega, **options)], now)

    def hold_heading(self, speed, angle=None, now=None, **options):
        if angle is not None:
            options["angle"] = angle
        self.start([dict(kind="heading", speed=speed, **options)], now)

    def drive_distance(self, distance, speed=200., *, now=None, **options):
        self.start([dict(kind="distance", distance=distance, speed=speed, **options)], now)

    def rotate_by(self, angle, now=None, **options):
        self.start([dict(kind="rotate_by", angle=angle, **options)], now)

    def rotate_to(self, angle, now=None, **options):
        self.start([dict(kind="rotate_to", angle=angle, **options)], now)

    def drive_arc(self, radius, angle, now=None, **options):
        self.start([dict(kind="arc", radius=radius, angle=angle, **options)], now)

    def cancel(self, reason="cancelled"):
        if self.state != "running":
            return MotorCommand(0., 0.)
        self.state, self.reason = "cancelled", reason
        self.v = self.w = 0.
        return MotorCommand(0., 0.)

    def stop(self):
        return self.cancel("stopped")

    def emergency_stop(self):
        self.cancel("emergency_stop")
        return EmergencyStop()

    def status(self):
        kind = self.actions[self.index]["kind"] if self.actions else None
        return dict(state=self.state, action=kind, index=self.index, progress=self.progress,
                    target_v=self.v, target_omega=self.w, heading_error=self.heading_error,
                    reason=self.reason, **(self.navigator.status() if self.navigator else {}))

    def _fail(self, reason):
        self.state, self.reason = "failed", reason
        self.v = self.w = 0.
        return MotorCommand(0., 0.)

    def _finish(self, now):
        self.v = self.w = 0.
        if self.index + 1 == len(self.actions):
            self.state, self.reason = "completed", "target_reached"
        else:
            self.index += 1
            self._begin(now)
        return MotorCommand(0., 0.)

    def _health(self, obs, need_pose):
        if obs.imu_sample is not None:
            if any(obs.imu_sample.gyro_saturated):
                return "gyro_saturated"
            if any(obs.imu_sample.accel_saturated):
                return "accel_saturated"
        for name in ("imu", "encoder"):
            health = getattr(obs, name + "_health")
            if health is None or health.state != "fresh":
                return name + "_" + (health.state if health else "missing")
        if need_pose:
            if obs.localization_health != "fresh":
                return "localization_" + obs.localization_health
            stamp = obs.last_valid_fix_time
            if stamp is None or not numeric(stamp) or stamp > obs.time + 1e-9:
                return "localization_missing"
            if obs.wall_fix is None or obs.wall_fix.pose is None or abs(obs.wall_fix.time - stamp) > 1e-8:
                return "localization_missing"
        return ""

    def _pose_jump(self, old, now, pose):
        if old is None:
            return False
        age = now - old[0]
        if age < -1e-9:
            return True
        last = old[1]
        speed = max(self.limits)
        linear = math.dist(last[:2], pose[:2])
        turn = abs(_wrap(math.degrees(last[2] - pose[2])))
        return (linear > self.opt["pose_jump_mm"] + age * speed * 1.5 or
                turn > self.opt["pose_jump_deg"] + age * math.degrees(2*speed/self.track) * 1.5)

    def _wheel_command(self, v, w, dt, accel, angular_accel):
        # Ramp both components together to preserve the curvature of a commanded arc.
        dv, dw = v - self.v, w - self.w
        divisor = max(1., abs(dv)/(accel*dt), abs(dw)/(angular_accel*dt))
        v = self.v + dv/divisor
        w = self.w + dw/divisor
        offset = math.radians(w)*self.track/2
        left, right = v-offset, v+offset
        factor = max(1., abs(left)/self.limits[0], abs(right)/self.limits[1])
        self.v, self.w = v/factor, w/factor
        return WheelSpeed(_clamp(left/factor, self.limits[0]), _clamp(right/factor, self.limits[1]))

    def _turn(self, error, rate, limit):
        self.heading_error = error
        return _clamp(self.opt["heading_kp"]*error - self.opt["heading_kd"]*rate, limit)

    def _signed_travel(self, pose):
        x, y, h = self.origin
        return (pose[0]-x)*math.cos(h) + (pose[1]-y)*math.sin(h)

    def update(self, obs, dt):
        if self.state != "running":
            return MotorCommand(0., 0.)
        now = obs.time
        if self.started is None:
            self.started = now
        if not numeric(dt) or dt <= 0 or not numeric(now) or now < self.started - 1e-9:
            return self._fail("invalid_time")
        row = self.actions[self.index]
        kind = row["kind"]
        if kind in POSE_ACTIONS:
            from pose_navigation import PoseNavigation
            if self.navigator is None:
                self.navigator = PoseNavigation(self, row)
            return self.navigator.update(obs, dt)
        if "timeout" in row and now - self.started > row["timeout"]:
            return self._fail("timeout")
        if kind == "stop":
            return self._finish(now)
        need_pose = kind in ("heading", "distance", "rotate_to")
        issue = self._health(obs, need_pose)
        fix = obs.wall_fix
        if not issue and kind == "distance" and self.active is None and fix.time < self.started - 1e-9:
            issue = "waiting_for_fix"
        if issue:
            self.reason = issue
            self.v = self.w = 0.
            if self.active is not None and issue in ("localization_degraded","localization_stale"):
                if self.loss_since is None:
                    self.loss_since = now
                if now - self.loss_since < self.opt["reacquire_timeout"]:
                    return MotorCommand(0.,0.)
            if self.active is None and not issue.endswith("saturated") and now-self.started < self.opt["startup_timeout"]:
                return MotorCommand(0., 0.)
            return self._fail(issue)
        self.loss_since = None
        self.reason = ""
        pose = obs.navigation_pose
        rate = math.degrees(obs.gyro_rad_s)
        if not all(math.isfinite(x) for x in (*pose, rate, obs.imu_time)):
            return self._fail("invalid_sample")
        if self.last_gyro:
            stamp, prev_rate = self.last_gyro
            elapsed = obs.imu_time - stamp
            if elapsed < -1e-9:
                return self._fail("imu_time_jump")
            self.rotation += .5*(rate+prev_rate)*elapsed
        self.last_gyro = (obs.imu_time, rate)
        if need_pose and self._pose_jump(self.last_nav, now, pose):
            return self._fail("localization_jump")
        self.last_nav = (now, pose)
        if self.active is None:
            self.active = self.last_progress = now
            self.initial_heading = math.degrees(pose[2])
            if kind == "distance":
                self.origin = fix.pose
        age = now-self.active
        speed = row.get("speed", self.opt["speed"])
        max_turn = row.get("turn_speed", self.opt["turn_speed"])
        accel = row.get("accel", self.opt["accel"])
        angular_accel = row.get("angular_accel", self.opt["angular_accel"])
        v = w = 0.
        heading = math.degrees(pose[2])
        if kind == "distance":
            distance = row["distance"]
            self.progress = self._signed_travel(pose)
            if self._pose_jump(self.last_fix, fix.time, fix.pose):
                return self._fail("localization_jump")
            new_fix = self.last_fix is None or fix.time > self.last_fix[0]
            if new_fix:
                self.fix_count += 1
            self.last_fix = (fix.time, fix.pose)
            measured = self._signed_travel(fix.pose)
            remaining = distance-self.progress
            tolerance = self.opt["distance_tolerance"]
            if abs(remaining) <= tolerance and abs(distance-measured) <= tolerance and abs(self.v) <= 15.:
                return self._finish(now)
            improvement = abs(distance)-abs(distance-measured)
            if abs(remaining) > tolerance:
                v = math.copysign(min(speed, math.sqrt(2*accel*abs(remaining)), 3*abs(remaining)), remaining)
            w = self._turn(_wrap(self.initial_heading-heading), rate, max_turn)
            budget = abs(distance)/min(speed, *self.limits) + speed/accel
        elif kind in ("rotate_by", "rotate_to", "arc"):
            relative = kind != "rotate_to"
            desired = row["angle"]
            self.progress = self.rotation if relative else heading
            error = desired-self.progress if relative else _wrap(desired-heading)
            initial_error = desired if relative else _wrap(desired-self.initial_heading)
            if abs(error) <= self.opt["angle_tolerance"] and abs(rate) <= self.opt["gyro_stop_dps"]:
                return self._finish(now)
            if kind == "arc":
                rad = row["radius"]
                max_turn = min(max_turn, math.degrees(abs(speed)/rad))
                angular_accel = min(angular_accel, math.degrees(accel/rad))
            braking = math.sqrt(2*angular_accel*abs(error))
            w = self._turn(error, rate, min(max_turn, braking))
            if kind != "arc":
                if abs(error) <= self.opt["angle_tolerance"]:
                    w = 0.
                elif abs(rate) < self.opt["min_turn_dps"] and abs(w) < self.opt["min_turn_dps"]:
                    w = math.copysign(min(max_turn, braking, self.opt["min_turn_dps"]), error)
            if kind == "arc":
                direction = math.copysign(1., speed)*math.copysign(1., desired)
                v = direction*rad*math.radians(w)
            if kind == "arc":
                signed_radius = math.copysign(rad, speed)*math.copysign(1., desired)
            else:
                signed_radius = 0.
            wheel_per_rad = (signed_radius-self.track/2, signed_radius+self.track/2)
            achievable = min(math.degrees(limit/abs(arm)) for limit,arm in
                             zip(self.limits, wheel_per_rad) if arm)
            budget = abs(initial_error)/min(max_turn, achievable) + max_turn/angular_accel
        else:
            self.progress = age
            duration = row.get("duration")
            if duration is not None and age >= duration:
                # Slew timed actions to rest before handing over to the next action.
                if abs(self.v) < 1e-6 and abs(self.w) < 1e-6:
                    return self._finish(now)
            else:
                v = row.get("speed", 0.) if kind == "velocity" else speed
                if kind == "heading":
                    w = self._turn(_wrap(row.get("angle", self.initial_heading)-heading), rate, max_turn)
                else:
                    requested = row.get("omega", 0.)
                    w = requested + self.opt["rate_kp"]*(requested-rate)
            budget = math.inf
        if kind == "distance" and new_fix:
            if improvement >= self.best + 1.:
                self.best = improvement
                self.last_progress = now
            elif self.fix_count >= 3 and now-self.last_progress > self.opt["no_progress_timeout"]:
                return self._fail("no_progress")
        if age > row.get("timeout", 4.*budget + 3.):
            return self._fail("timeout")
        return self._wheel_command(v, w, dt, accel, angular_accel)
