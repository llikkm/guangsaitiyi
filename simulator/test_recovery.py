"""Parked recovery, replay boundaries and 180-degree ambiguity regressions."""
import math
import unittest
from unittest.mock import patch

from experiments.recovery_bench import run
from relocalization import Recovery
from robot_api import MotorCommand, ScanSample
from sil_core import RECOVERY_REFERENCE, Simulation, settings
from wall_localization import RectangleLocator, WallFix, WallTracker


class RecoveryTests(unittest.TestCase):
    def test_clipped_multi_turn_recovers_without_correcting_raw_odometry(self):
        data = run('multi',42,True)
        self.assertGreater(data['rotation_deg'],720)
        self.assertGreater(data['clipped_ticks'],100)
        self.assertGreater(data['parked_odom_error_deg'],30)
        self.assertLess(data['recovery_after_release_s'],1.2)
        self.assertLess(data['recovery_mm'],5)
        self.assertLess(data['recovery_deg'],1)
        self.assertEqual(data['wrong_fixes'],0)

    def test_symmetric_candidates_and_repeated_frame_cannot_confirm(self):
        tracker = WallTracker(RectangleLocator(3000,2000))
        def fix(t,p):
            return WallFix(t,p,None,1.,0.,'ok')
        odom = (1480,1000,0)
        tracker.anchor = (fix(0,odom),odom)
        recovery = Recovery(tracker)
        recovery.request(0,'operator')
        recovery.quiet = 0
        def scan(t):
            return ScanSample(t,t,(),(t-.05,t))
        for t in (.2,.3,.4):
            with patch.object(recovery,'geometry',return_value=[fix(t,(1520,1000,math.pi))]):
                self.assertEqual(recovery.update(scan(t),(),odom).status,'ambiguous_heading')
        self.assertEqual(tracker.anchor[0].time,0)
        odom=(400,500,0)
        tracker.anchor=fix(0,odom),odom
        for t in (.5,.5,.6,.7):
            with patch.object(recovery,'geometry',return_value=[fix(t,odom)]):
                result=recovery.update(scan(t),(),odom)
            self.assertEqual(result.pose is not None,t==.7)
        self.assertEqual(recovery.count,1)

    def test_manual_recovery_replays_without_reset_or_task_restart(self):
        options=settings(RECOVERY_REFERENCE)
        sim=Simulation(options)
        sim.start_motion(0,[dict(kind='distance',distance=500,speed=150)])
        rows=[]
        for tick in range(240):
            if tick==50: sim.trip(0,'operator_test')
            if tick==70: sim.relocalize_requests.add(0)
            rows.append(sim.step())
        suite=sim.world.suites[0]
        self.assertEqual(suite.recovery.count,1)
        self.assertEqual(sim.supervisors[0].state,'fault')
        self.assertNotEqual(sim.motion_status(0)['state'],'running')
        self.assertEqual(sim.commands[0],MotorCommand(0,0))
        replay=Simulation(options,replay=True)
        for row in rows: replay.step(row)
        self.assertEqual(replay.world.suites[0].tracker.anchor,suite.tracker.anchor)
        self.assertEqual(replay.world.suites[0].recovery.count,1)

    def test_scan_must_start_after_settling_and_feedback_must_be_fresh(self):
        sim=Simulation(settings(RECOVERY_REFERENCE))
        suite=sim.world.suites[0]
        r=suite.recovery
        r.request(1,'operator')
        r.observe(1.1,(0,0),0,False,True,.01)
        mixed=ScanSample(1.3,1.4,(),(1.2,1.3))
        with patch.object(r,'geometry',side_effect=AssertionError("mixed frame used")):
            self.assertEqual(r.update(mixed,(),(0,0,0)).status,'waiting_still')
            r.observe(1.4,(0,0),0,False,False,.01)
            later=ScanSample(1.8,1.9,(),(1.7,1.8))
            self.assertEqual(r.update(later,(),(0,0,0)).status,'waiting_still')

    def test_moving_center_crossing_recovers_without_stopping(self):
        options = settings(RECOVERY_REFERENCE)
        options["scene"] = dict(poses=[[1050,1000,0],[2800,1800,0]], pieces=[])
        sim = Simulation(options)
        w = sim.world
        r = w.suites[0].recovery
        states = set()
        for _ in range(360):
            w.step(((.75,.75),(0.,0.)))
            states.add(r.state)
        self.assertIn("crossing_center", states)
        self.assertNotIn("waiting_still", states)
        self.assertEqual(r.state,"tracking")
        self.assertLess(math.dist(w.observation(0).navigation_pose[:2],w.cars[0].body.position),15)

    def test_center_exit_requires_distinct_scans_and_trusted_prediction(self):
        tracker = WallTracker(RectangleLocator(3000,2000))
        odom = (1200,1000,0)
        good = WallFix(0,odom,None,1.,0.,"ok")
        tracker.anchor = good,odom
        r = Recovery(tracker,True)
        r.state = "crossing_center"
        with patch.object(tracker.locator,"locate",return_value=good):
            for stamp in (.1,.1):
                self.assertIsNone(r.track_center_exit((),stamp,odom).pose)
        mirror = WallFix(.2,(1800,1000,math.pi),None,1.,0.,"ok")
        with patch.object(tracker.locator,"locate",return_value=mirror):
            self.assertEqual(r.track_center_exit((),.2,odom).status,"center_exit_mismatch")
        self.assertEqual(r.state,"waiting_still")
        self.assertEqual(tracker.anchor,(good,odom))

    def test_arriving_frame_wins_over_timeout_on_same_physics_tick(self):
        options = settings(RECOVERY_REFERENCE)
        options["sensors"]["mode"] = "Stress"
        options["sensors"]["lidar"].update(lidar_model="dense")
        sim = Simulation(options)
        world = sim.world
        suite = world.suites[0]
        for _ in range(world.c["rate"]):
            suite.lidar.frame_loss = float(suite.lidar.frame_index in (3,4))
            world.step(((0,0),(0,0)))
            self.assertIsNone(suite.recovery.started)
        self.assertEqual(suite.recovery.state, "tracking")
        self.assertEqual(suite.recovery.count, 0)

    def test_blackout_and_center(self):
        blackout=run('occlusion',17,True)
        self.assertLess(blackout['recovery_after_release_s'],1)
        self.assertEqual(blackout['wrong_fixes'],0)
        center=run('center',17,True)
        self.assertIsNone(center['final_mm'])
        self.assertEqual(center['wrong_fixes'],0)
        approached=run('approach_center',42,True)
        self.assertIsNone(approached['recovery_after_release_s'])
        self.assertIn('ambiguous_heading',approached['parked_frames'])
        self.assertEqual(approached['wrong_fixes'],0)
