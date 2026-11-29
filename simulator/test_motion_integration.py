"""Motion ownership, safety and playback through the production SIL entry."""
import io
import json
import unittest

from sil import execute, inputs
from sil_core import MOTION_REFERENCE, Simulation, settings


def profile():
    options = settings(MOTION_REFERENCE)
    options["scene"] = dict(pieces=[], poses=[[650, 650, 0], [2450, 1500, 3.14]])
    return options


class MotionIntegrationTests(unittest.TestCase):
    def test_team_selection_limits_and_replay(self):
        o = profile()
        o["motion"] = {"left_limit": 85, "right_limit": 140}
        o["motion_test"] = {"team": 1, "actions": [
            {"kind": "velocity", "speed": 500, "omega": 90, "duration": .8}]}
        sim = Simulation(o)
        stream = io.StringIO()
        execute(sim, 260, stream=stream)
        self.assertEqual(sim.motion_status(1)["state"], "completed")
        self.assertIsNone(sim.motion_status(0))
        stream.seek(0)
        meta = json.loads(next(stream))
        self.assertEqual(meta["software"], "2.3.2")
        meta["options"]["teams"][1]["controller"] = "not-installed.py"
        replay = Simulation(meta["options"], meta["seed"], replay=True)
        moving = False
        def observe(world):
            nonlocal moving
            cmd = replay.commands[1]
            if hasattr(cmd, "left"):
                self.assertLessEqual(abs(cmd.left), 85.000001)
                self.assertLessEqual(abs(cmd.right), 140.000001)
                moving |= abs(cmd.left) > 10
        execute(replay, 0, recorded=inputs(stream), on_step=observe)
        self.assertTrue(moving)
        self.assertEqual(sim.motion_status(1), replay.motion_status(1))
        self.assertEqual(sim.world.observation(1), replay.world.observation(1))

    def test_emergency_and_reset_do_not_resume_task(self):
        sim = Simulation(profile())
        action = [{"kind":"rotate_by","angle":720}]
        sim.start_motion(0, action)
        for _ in range(35): sim.step()
        sim.trip(0)
        sim.step()
        self.assertEqual(sim.supervisors[0].state, "fault")
        self.assertEqual(sim.pwm[0], (0., 0.))
        self.assertIn(sim.motion_status(0)["state"], ("failed","cancelled"))
        with self.assertRaises(ValueError): sim.start_motion(0, action)
        sim.reset_fault(0)
        for _ in range(20): sim.step()
        self.assertEqual(sim.pwm[0], (0., 0.))
        sim.start_motion(0, action)
        self.assertEqual(sim.motion_status(0)["state"], "running")

    def test_cancel_and_release_to_original_controller(self):
        sim = Simulation(profile())
        sim.start_motion(0,[{"kind":"distance","distance":450,"speed":180}])
        for _ in range(50): sim.step()
        sim.cancel_motion(0)
        sim.step()
        self.assertEqual(sim.motion_status(0)["state"], "cancelled")
        self.assertEqual(sim.pwm[0], (0.,0.))
        self.assertNotEqual(sim.supervisors[0].state, "fault")
        sim.release_motion(0)
        for _ in range(8): sim.step()
        self.assertFalse(sim.motion_owned[0])
        self.assertNotEqual(sim.pwm[0], (0.,0.))

    def test_invalid_job_preserves_active_job(self):
        sim = Simulation(profile())
        sim.start_motion(0,[{"kind":"rotate_by","angle":360}])
        before = sim.motion_status(0)
        with self.assertRaises(ValueError):
            sim.start_motion(0,[{"kind":"unknown"}])
        self.assertEqual(sim.motion_status(0), before)

    def test_standard_true_endpoints(self):
        from experiments.motion_bench import cases, run
        standard = {c.name:c for c in cases()}
        for name,mode in (("reverse","Ideal"),("turn_+720","Nominal"),("turn_-720","Ideal"),
                          ("absolute_wrap","Ideal"),("arc","Ideal"),("square","Stress")):
            with self.subTest(name=name,mode=mode):
                row = run(standard[name],mode,42)
                self.assertEqual(row["state"],"completed")
                self.assertLess(abs(row["yaw_error_deg"]),7.)
                self.assertLess(row["end_xy_error_mm"],35.)

    def test_fault_injection_uses_real_plant(self):
        from experiments.motion_bench import cases, run
        standard = {c.name:c for c in cases()}
        for name,reason in (("wall_spin","no_progress"),("localization_loss","localization_stale")):
            row = run(standard[name],"Ideal",42)
            self.assertEqual((row["state"],row["reason"]),("failed",reason))
            self.assertLess(row["forward_mm"],200.)
            self.assertLess(row["stop_body_speed_mm_s"],1.)
