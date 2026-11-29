"""Nonblocking map-pose tasks. All feedback comes from Observation."""
import math

from motion import MotionController, _wrap
from robot_api import MotorCommand

STOP = MotorCommand(0., 0.)
POSITION_MM = 18.
HEADING_DEG = 3.


class PoseNavigation:
    def __init__(self, drive, goal):
        self.drive = drive
        self.goal = goal
        self.segment = MotionController(drive.track, *drive.limits, drive.opt)
        self.phase = "plan"
        self.origin = None
        self.error = self.yaw_error = None
        self.last_pose = self.confirm_stamp = self.confirm_pose = None
        self.confirm_since = self.confirm_counts = None
        self.waiting = self.crossing = False
        self.was_tracking = False

    def status(self):
        return dict(goal=[self.goal["x"], self.goal["y"], self.goal.get("angle")],
                    algorithm=self.goal["kind"][5:], phase=self.phase, origin=self.origin,
                    position_error=self.error, final_heading_error=self.yaw_error)

    def brake(self):
        self.drive.v = self.drive.w = 0.
        return STOP

    def update(self, obs, dt):
        d, g = self.drive, self.goal
        pose = obs.navigation_pose
        rate = math.degrees(obs.gyro_rad_s)
        if not all(math.isfinite(z) for z in (*pose, rate)):
            return d._fail("invalid_sample")
        dx, dy = g["x"]-pose[0], g["y"]-pose[1]
        self.error = math.hypot(dx, dy)
        heading = math.degrees(pose[2])
        bearing = math.degrees(math.atan2(dy, dx))
        turn = _wrap(bearing-heading)
        self.yaw_error = _wrap(g["angle"]-heading) if "angle" in g else None
        d.heading_error = self.yaw_error if self.error <= POSITION_MM and self.yaw_error is not None else turn
        d.progress = self.error
        if obs.time-d.started >= g.get("timeout", 45.):
            return d._fail("navigation_timeout")
        issue = d._health(obs, False)
        recovery = (obs.recovery_status or {}).get("state")
        age = obs.localization_age_s
        stamp = obs.last_valid_fix_time
        bridge = (self.was_tracking and recovery == "crossing_center" and
                  age is not None and 0 <= age <= 1.25 and
                  stamp is not None and 0 <= obs.time-stamp <= 1.25 and
                  obs.lidar_health and obs.lidar_health.state == "fresh")
        fix = obs.wall_fix
        fresh = not d._health(obs, True) and obs.lidar_health and obs.lidar_health.state == "fresh"
        if issue or not (fresh or bridge):
            self.was_tracking = False
            self.waiting = True
            self.crossing = False
            self.confirm_stamp = self.last_pose = None
            self.phase = "waiting_localization"
            d.reason = issue or ("localization_" + obs.localization_health)
            return self.brake()
        if self.waiting or self.crossing and not bridge:
            self.phase = "plan"
            self.last_pose = None
        self.waiting = False
        if d._pose_jump(self.last_pose, obs.time, pose):
            return d._fail("localization_jump")
        self.last_pose = (obs.time, pose)
        if fresh:
            self.was_tracking = True
            if self.origin is None:
                self.origin = list(pose[:2])
        speed = g.get("speed", 300.)
        accel = g.get("accel", d.opt["accel"])
        angular_accel = g.get("angular_accel", d.opt["angular_accel"])
        limit = g.get("turn_speed", 120.)
        d.reason = ""
        if bridge:
            self.crossing = True
            self.confirm_stamp = None
            if self.error <= POSITION_MM:
                if self.yaw_error is None or abs(self.yaw_error) <= HEADING_DEG:
                    self.phase = d.state = "predicted_unconfirmed"
                    d.reason = "center_no_valid_fix"
                else:
                    self.phase = "waiting_final_heading_fix"
                return self.brake()
            if self.phase not in ("drive","steer","crossing") or abs(turn) > 40:
                self.phase = "waiting_exit_fix"
                return self.brake()
            self.phase = "crossing"
            v = min(speed, math.sqrt(2*accel*self.error), 3*self.error)
            return d._wheel_command(v,d._turn(turn,rate,limit),dt,accel,angular_accel)
        self.crossing = False

        # A final heading turn or a correction starts only with a current wall fix.
        if self.error <= POSITION_MM and (self.yaw_error is None or abs(self.yaw_error) <= HEADING_DEG):
            if self.phase != "confirm":
                self.phase = "confirm"
                self.confirm_since = obs.time
                self.confirm_stamp = None
            elif (fix.time >= self.confirm_since and
                  (self.confirm_stamp is None or fix.time > self.confirm_stamp)):
                quiet = (self.confirm_stamp is not None and
                         max(abs(a-b) for a,b in zip(obs.encoder_counts,self.confirm_counts)) <= 1 and
                         math.dist(fix.pose[:2],self.confirm_pose[:2]) <= 4.)
                at_goal = math.dist(fix.pose[:2],(g["x"],g["y"])) <= POSITION_MM
                aligned = self.yaw_error is None or abs(_wrap(g["angle"]-math.degrees(fix.pose[2]))) <= HEADING_DEG
                self.confirm_stamp, self.confirm_pose = fix.time, fix.pose
                self.confirm_counts = obs.encoder_counts
                if quiet and at_goal and aligned and abs(rate) <= d.opt["gyro_stop_dps"]:
                    self.phase = "confirmed"
                    return d._finish(obs.time)
            return self.brake()
        if self.phase == "confirm":
            self.phase = "plan"
        if self.phase in ("turn","drive","final_turn"):
            cmd = self.segment.update(obs, dt)
            d.v, d.w = self.segment.v, self.segment.w
            if self.segment.state == "failed":
                return d._fail(self.segment.reason)
            if self.segment.state == "completed":
                self.phase = "plan"
            return cmd
        if self.error <= POSITION_MM:
            self.phase = "final_turn"
            self.segment.rotate_to(g["angle"],obs.time,turn_speed=limit,angular_accel=angular_accel)
            return self.brake()
        if g["kind"] == "pose_segmented":
            if abs(turn) > 3.:
                self.phase = "turn"
                self.segment.rotate_to(bearing,obs.time,turn_speed=limit,angular_accel=angular_accel)
            else:
                self.phase = "drive"
                self.segment.drive_distance(self.error,speed,now=obs.time,accel=accel,turn_speed=limit)
            return self.brake()
        self.phase = "steer"
        v = min(speed, math.sqrt(2*accel*self.error), 2.5*self.error)
        v *= max(0., math.cos(math.radians(turn)))**2
        w = d._turn(turn, rate, limit)
        return d._wheel_command(v,w,dt,accel,angular_accel)
