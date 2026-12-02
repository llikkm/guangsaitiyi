import math
import unittest

from piece_push import clearance
from push_motion236 import PushMotion236
from push_setup236 import DEFAULTS
from sil_core import PUSH_REFERENCE, Simulation, configure_push_test, settings
from vehicle import bumper_points


def trial(seed=42, fixture=None):
    options = settings(PUSH_REFERENCE)
    if fixture:
        options["teams"][0].setdefault("vehicle", {}).update(fixture)
    configure_push_test(options, 0, seed)
    sim = Simulation(options, seed)
    c = sim.world.cars[0].c
    job = PushMotion236(sim.motions[0].drive, 0, c, bumper_points(c), 300, 0, DEFAULTS)
    sim.motions[0] = job
    return sim, job


class PushMotion236Tests(unittest.TestCase):
    def test_completed_observed_run_and_speed_stages(self):
        sim, job = trial()
        stages = set()
        for _ in range(6000):
            sim.step()
            stages.add(job.speed_stage)
            if job.state != "running":
                break
        self.assertEqual(job.reason, "visually_confirmed_goal")
        self.assertGreater(sim.world.match.scores[0], 0)
        self.assertTrue({"free", "approach", "contact", "push", "goal"} <= stages)

    def test_route_clears_other_disc_and_uses_alternate_goal(self):
        _, job = trial()
        job.point = (1500., 1000.)
        # A piece far enough downfield to choose a safe alternate entry line.
        job.visible_others = [(550., 1000.), (1700., 1430.)]
        self.assertEqual(job.channel_risk(job.point, job.goal, job.visible_others), ("high", 1))
        start = (950., 1520.)
        path = job.route(start)
        self.assertTrue(path)
        self.assertNotEqual(job.goal, job.center_goal)
        self.assertNotEqual(job.channel, "high")
        for a,b in zip([start]+path,path):
            self.assertTrue(job.inside(b))
            for p in [job.point, *job.visible_others]:
                self.assertGreaterEqual(clearance(a,b,p), job.exclusion)
        job.visible_others = [(1450., 1000.)]
        self.assertFalse(job.route(start))

    def test_u_contact_uses_local_rail_and_chassis_distance(self):
        _, job = trial(fixture=dict(bumper="custom",
                                   custom_outline=[[55,55],[0,55],[0,-55],[55,-55]]))
        test_x = job.front+65+job.radius
        self.assertGreater(job.contact_gap(test_x, 0), job.contact_gap(test_x, 55)+10)
        self.assertTrue(math.isfinite(job.contact_gap(test_x, -55)))

    def test_lost_frame_caps_previous_fast_setpoint_immediately(self):
        _, job = trial()
        job.phase = "PUSH"
        job.raw = None
        job.drive.v,job.drive.w = 480.,20.
        cmd = job.velocity(40,0,.01)
        self.assertLessEqual(max(cmd.left,cmd.right),40.)

    def test_route_can_exit_planning_margin_without_entering_swept_body(self):
        _,job = trial()
        obstacle = (1500,1000)
        edge = 1500+job.body_radius+job.radius+12
        self.assertTrue(job.segment_clear((edge,1000),(edge+60,1000),[obstacle]))
        self.assertFalse(job.segment_clear((edge,1000),(edge-60,1000),[obstacle]))


if __name__ == "__main__":
    unittest.main()
