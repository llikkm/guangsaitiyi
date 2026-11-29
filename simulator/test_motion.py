"""Standard motion routines against observations only and workbench controls."""
from dataclasses import replace
import math
import unittest
from unittest.mock import patch

from motion import MotionController
from robot_api import EmergencyStop, MotorCommand, SampleHealth
from sil_core import MOTION_REFERENCE, Simulation, settings


class MotionModuleTests(unittest.TestCase):
    def setUp(self):
        self.obs = Simulation(settings(MOTION_REFERENCE)).world.observation(0)
        self.motion = MotionController(145., 100., 240.)

    def test_asymmetric_limits_preserve_instantaneous_curvature(self):
        motion = self.motion
        motion.set_velocity(300., -100., accel=1e6, angular_accel=1e6)
        cmd = motion.update(self.obs, .01)
        wanted_w = -100. * (1 + motion.opt["rate_kp"])
        offset = math.radians(wanted_w)*145/2
        self.assertAlmostEqual(cmd.left,100.)
        self.assertAlmostEqual(cmd.right/cmd.left, (300.+offset)/(300.-offset))

    def test_gyro_integrates_new_samples_once_and_keeps_turn_count(self):
        self.motion.rotate_by(720)
        for i in range(51):
            obs = replace(self.obs, time=i*.1, imu_time=i*.1, gyro_rad_s=math.radians(90.))
            self.motion.update(obs,.1)
            self.motion.update(replace(obs,time=obs.time+.005),.005)
        self.assertAlmostEqual(self.motion.progress,450.)
        self.assertEqual(self.motion.state,"running")

    def test_no_odometry_only_completion(self):
        motion = self.motion
        motion.drive_distance(80., 100.)
        initial = self.obs.wall_fix
        x,y,h = initial.pose
        for i in range(160):
            stamp = (i//10)*.1
            fix = replace(initial,time=stamp)
            obs = replace(self.obs,time=.01*i,imu_time=.01*i,wall_fix=fix,last_valid_fix_time=stamp,
                          corrected_pose=(x+min(i,80)*math.cos(h),y+min(i,80)*math.sin(h),h))
            motion.update(obs,.01)
        self.assertEqual(motion.reason,"no_progress")

    def test_startup_and_health_interruptions(self):
        for state in ("missing","stale","saturated"):
            with self.subTest(state=state):
                self.motion.rotate_by(90)
                self.motion.update(self.obs,.01)
                packet = replace(self.obs,time=.1,imu_health=SampleHealth(state,.1))
                self.assertEqual(self.motion.update(packet,.01),MotorCommand(0,0))
                self.assertEqual(self.motion.reason,"imu_"+state)
        self.motion.rotate_to(90)
        packet = replace(self.obs, time=30., localization_health="uninitialized")
        self.motion.update(packet,.01)
        self.assertEqual(self.motion.state,"running")
        self.motion.update(replace(packet,time=31.),.01)
        self.assertEqual(self.motion.state,"failed")

    def test_absolute_jump_timeout_stop(self):
        self.motion.hold_heading(100., 90.)
        self.motion.update(self.obs,.01)
        x,y,h=self.obs.navigation_pose
        self.motion.update(replace(self.obs,time=.01,corrected_pose=(x,y,h+1.)),.01)
        self.assertEqual(self.motion.reason,"localization_jump")
        self.motion.rotate_by(720., timeout=.05)
        self.motion.update(self.obs,.01)
        self.assertEqual(self.motion.update(replace(self.obs,time=.06),.01),MotorCommand(0,0))
        self.assertEqual(self.motion.reason,"timeout")
        self.motion.set_velocity(100.)
        self.assertIsInstance(self.motion.emergency_stop(), EmergencyStop)
        self.assertEqual(self.motion.update(self.obs,.01),MotorCommand(0,0))

    def test_motion_editor_sequence_launch_and_display(self):
        import tkinter as tk
        from studio import MotionEditor, Workbench
        from sil_view import motion_dashboard
        root=tk.Tk()
        root.withdraw()
        try:
            ui=Workbench(root)
            editor=MotionEditor(ui)
            editor.team.set("乙车")
            editor.values["distance"].set("-300")
            editor.append()
            editor.edit_fields({"kind":"rotate_by","angle":720})
            editor.append()
            with patch.object(ui,"launch") as launch:
                editor.apply(True)
                launch.assert_called_once_with(False,motion=True)
            saved=ui.collect()["motion_test"]
            self.assertEqual(saved["team"],1)
            self.assertEqual([a["kind"] for a in saved["actions"]],["distance","rotate_by"])
            self.assertEqual(saved["actions"][1]["angle"],720)
            self.assertTrue(any("Progress" in line for line in motion_dashboard(self.motion.status())))
        finally:
            root.destroy()
