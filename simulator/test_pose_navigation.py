"""Pose-task regressions, including safety, confirmation and reproducible replay."""
import unittest
from dataclasses import replace

from experiments.pose_bench import cases, run
from motion import MotionController
from robot_api import MotorCommand, SampleHealth, WheelSpeed
from sil import header
from sil_core import NAVIGATION_REFERENCE, Simulation, settings


class PoseNavigationTests(unittest.TestCase):
    def setUp(self):
        self.options = settings(NAVIGATION_REFERENCE)
        self.sim = Simulation(self.options)
        self.obs = self.sim.world.observation(0)

    def test_workbench_navigation_fields_and_recorded_profile(self):
        import tkinter as tk
        from unittest.mock import patch
        from studio import Workbench, MotionEditor
        root=tk.Tk()
        root.withdraw()
        try:
            ui=Workbench(root)
            editor=MotionEditor(ui)
            editor.edit_fields(dict(kind="pose_continuous",x=850,y=620))
            self.assertEqual(editor.values["angle"].get(),"")
            editor.values["angle"].set("-90")
            editor.team.set("乙车")
            with patch.object(ui,"launch") as launch:
                editor.apply(True)
                launch.assert_called_once_with(False,motion=True)
            test=ui.collect()["motion_test"]
            self.assertEqual(test["team"],1)
            self.assertEqual(test["actions"][0]["angle"],-90.)
            self.assertEqual(test["actions"][0]["kind"],"pose_continuous")
        finally:
            root.destroy()

    def test_configuration_and_cancel(self):
        for x, algorithm in ((-1,"continuous"),(200,"other"),(float("nan"),"segmented")):
            with self.assertRaises(ValueError):
                self.sim.navigate_to(0,x,500,algorithm=algorithm)
        self.sim.navigate_to(0,800,500)
        self.sim.cancel_motion(0)
        self.sim.step()
        self.assertEqual(self.sim.motion_status(0)["state"],"cancelled")
        self.assertEqual(self.sim.pwm[0],(0,0))

    def test_confirmation_needs_post_stop_frames(self):
        m = MotionController(140,500,500)
        x,y,_ = self.obs.navigation_pose
        m.go_to_pose(x,y)
        for i in range(10):
            m.update(replace(self.obs,time=i/100),.01)
        self.assertEqual(m.state,"running")
        for stamp in (.1,.2):
            fix=replace(self.obs.wall_fix,time=stamp)
            m.update(replace(self.obs,time=stamp,last_valid_fix_time=stamp,wall_fix=fix),.01)
        self.assertEqual(m.state,"completed")

    def test_crossing_requires_window_and_healthy_feedback(self):
        for problem in ("expired","imu","stale_lidar","saturated","ordinary_loss"):
            m=MotionController(140,600,600)
            x,y,_=self.obs.navigation_pose
            m.go_to_pose(x+800,y,algorithm="continuous")
            m.update(self.obs,.01)
            frame=replace(self.obs,time=.6,localization_health="stale",
                          localization_age_s=.6,last_valid_fix_time=0.,
                          recovery_status={"state":"crossing_center"},wall_fix=None)
            self.assertIsInstance(m.update(frame,.01),WheelSpeed)
            if problem=="expired": bad=replace(frame,time=1.26,localization_age_s=1.26)
            elif problem=="imu": bad=replace(frame,imu_health=SampleHealth("stale",.2))
            elif problem=="stale_lidar": bad=replace(frame,lidar_health=SampleHealth("stale",.8))
            elif problem=="saturated": bad=replace(frame,imu_sample=replace(frame.imu_sample,gyro_saturated=(False,False,True)))
            else: bad=replace(frame,recovery_status={"state":"waiting_still"})
            self.assertEqual(m.update(bad,.01),MotorCommand(0,0))
            self.assertEqual(m.status()["phase"],"waiting_localization")

    def test_center_stop_and_recovery(self):
        special={c[0]:c for c in cases()}
        for algorithm in ("segmented","continuous"):
            for name, expected in (("fast_center","completed"),("center_stop","predicted_unconfirmed"),
                                   ("restore","completed"),("slow_center","failed")):
                r,_=run((special[name],algorithm))
                self.assertEqual(r["state"],expected,(name,algorithm,r))
                if name=="restore": self.assertGreaterEqual(r["recoveries"],1)

    def test_estop_and_replay_never_restart_task(self):
        self.sim.navigate_to(0,850,580,90,algorithm="continuous")
        replay=Simulation(header(self.sim)["options"],replay=True)
        for tick in range(150):
            if tick==80: self.sim.trip(0)
            row=self.sim.step()
            replay.step(row)
        self.assertEqual(self.sim.supervisors[0].state,"fault")
        self.assertEqual(replay.motion_status(0),self.sim.motion_status(0))
        self.sim.reset_fault(0)
        self.sim.step()
        self.assertEqual(self.sim.motion_status(0)["state"],"cancelled")
        self.assertEqual(self.sim.pwm[0],(0,0))
