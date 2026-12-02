"""Telemetry-only midfield traffic. Patrols its own half and yields on stale pose."""
import math


class Controller:
    def reset(self, options):
        self.route = [(2200, 1600), (1950, 1250), (1950, 750), (2400, 750), (2400, 1550)]
        self.index = 0

    def update(self, robot, dt):
        if robot.localization_health != "fresh":
            return robot.stop()
        x, y, theta = robot.navigation_pose
        goal = self.route[self.index]
        if math.dist((x, y), goal) < 65:
            self.index = (self.index + 1) % len(self.route)
            goal = self.route[self.index]
        error = math.remainder(math.atan2(goal[1]-y, goal[0]-x)-theta, math.tau)
        speed = 180*max(0., math.cos(error)) if abs(error)<1.1 else 0.
        turn = max(-90., min(90., error*120))
        return robot.set_wheel_speed(speed-turn, speed+turn)
