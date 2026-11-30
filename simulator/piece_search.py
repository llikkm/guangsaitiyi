"""Finite search of the central deployment area, driven only by Observation."""
import math
from robot_api import MotorCommand

STOP = MotorCommand(0, 0)


class PieceSearch:
    def __init__(self, drive, team, center, side, clearance, now):
        self.drive, self.team = drive, team
        cx, cy = center
        sign = 1 if side == 0 else -1
        heading = 0 if side == 0 else 180
        self.stations = [(cx-sign*750, cy, heading), (cx-sign*750, cy+sign*320, heading)]
        self.station = self.scan = 0
        self.state, self.phase, self.reason = "running", "prepare", ""
        self.started = now
        self.selected = self.discovery = self.lost = None
        self.clearance = clearance
        self.goal = None
        self.commanded = False

    def status(self):
        return dict(state=self.state, action="piece_search", phase=self.phase, reason=self.reason,
                    target_v=self.drive.v, target_omega=self.drive.w, selected=self.selected,
                    discovery=self.discovery, search_goal=self.goal)

    def cancel(self, reason="cancelled"):
        if self.state == "running":
            self.drive.cancel(reason)
            self.state, self.reason = "cancelled", reason
        return STOP

    def fail(self, reason):
        self.drive.cancel(reason)
        self.state, self.reason = "failed", reason
        return STOP

    def update(self, obs, dt):
        if self.state != "running":
            return STOP
        if obs.time-self.started > 45:
            return self.fail("search_timeout")
        issue = next((name+"_"+state for name, state in (
            ("localization", obs.localization_health),
            ("imu", obs.imu_health.state if obs.imu_health else "missing"),
            ("encoder", obs.encoder_health.state if obs.encoder_health else "missing"))
            if state != "fresh"), None)
        if issue:
            self.reason = issue
            self.drive.cancel()
            self.commanded = False
            self.goal = None
            if self.lost is None:
                self.lost = obs.time
            if obs.time-self.lost > 2.0:
                return self.fail(issue)
            return STOP
        self.lost = None
        self.reason = ""
        x, y, _ = obs.navigation_pose
        fresh = [t for t in obs.piece_tracks if t.team == self.team and obs.time-t.timestamp <= .3]
        if self.selected is None and fresh:
            target = min(fresh, key=lambda t: math.hypot(t.x-x, t.y-y))
            self.discovery = obs.time
            self.selected = target.track_id
            self.phase = "select"
            self.commanded = False
            self.drive.cancel()
            return STOP
        if self.selected is not None:
            t = next((t for t in fresh if t.track_id == self.selected), None)
            if t is None:
                if self.phase != "reacquire":
                    self.wait_since = obs.time
                self.phase, self.commanded, self.goal = "reacquire", False, None
                self.drive.cancel()
                if obs.time-self.wait_since > 1:
                    return self.fail("target_expired")
                return STOP
            self.phase = "approach"
            # Brake before an observed disc reaches the swept vehicle envelope.
            corridor = self.clearance - 85
            frame = obs.camera
            if frame and obs.time-frame.timestamp <= .3:
                for p in frame.pieces:
                    if (0 < p.forward_mm < self.clearance and abs(p.lateral_mm) < corridor
                            and math.hypot(p.forward_mm,p.lateral_mm) < self.clearance-40):
                        return self.fail("piece_inside_braking_distance")
            dx, dy = t.x-x, t.y-y
            dist = math.hypot(dx, dy)
            if dist < self.clearance-40:
                return self.fail("inside_standoff")
            if self.commanded and math.hypot(t.x-self.aim[0], t.y-self.aim[1]) > 45:
                self.commanded = False
            if not self.commanded:
                self.aim = (t.x,t.y)
                h = math.atan2(dy, dx)
                self.goal = [t.x-self.clearance*math.cos(h), t.y-self.clearance*math.sin(h)]
                self.drive.go_to_pose(*self.goal, heading=math.degrees(h), algorithm="continuous",
                                      now=obs.time, speed=180)
                self.commanded = True
            cmd = self.drive.update(obs, dt)
            if self.drive.state == "completed":
                if abs(dist-self.clearance) <= 32 and obs.camera and t.timestamp == obs.camera.timestamp:
                    self.state, self.reason = "completed", "confirmed_standoff"
                self.commanded = False
            elif self.drive.state != "running":
                return self.fail(self.drive.reason)
            return cmd
        if self.station >= len(self.stations):
            return self.fail("area_exhausted")
        sx, sy, heading = self.stations[self.station]
        if not self.commanded:
            if self.phase == "prepare":
                self.goal = [sx, sy]
                self.drive.go_to_pose(sx, sy, heading, now=obs.time)
            else:
                self.goal = None
                self.drive.rotate_to(heading + (-32, 32, 0)[self.scan], now=obs.time)
            self.commanded = True
        cmd = self.drive.update(obs, dt)
        if self.drive.state == "completed":
            self.commanded = False
            if self.phase == "prepare":
                self.phase = "scan"
            else:
                self.scan += 1
                if self.scan == 3:
                    self.scan = 0
                    self.station += 1
                    self.phase = "prepare"
        elif self.drive.state != "running":
            return self.fail(self.drive.reason)
        return cmd
