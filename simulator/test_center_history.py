import io
import json
import math
import unittest
from unittest.mock import patch

from experiments.v234a_center import trial
from robot_api import ScanSample
from sil import execute, header, inputs
from sil_core import CENTER_REFERENCE, Simulation, settings
from wall_localization import WallFix


class CenterHistoryTests(unittest.TestCase):
    def test_center_stop_then_depart_and_cold_ambiguity(self):
        parked = trial("stop5","Nominal")
        self.assertLess(abs(parked["pause_x"]-1500),60)
        self.assertGreater(parked["fresh_pct"],98)
        self.assertEqual(parked["release_to_fresh_s"],0.)
        self.assertEqual(parked["wrong_branch"],0)
        self.assertEqual(trial("cold","Nominal")["fresh_ticks"],0)

    def test_stationary_constraints_only_navigation(self):
        o = settings(CENTER_REFERENCE)
        o["sensors"]["mode"] = "Nominal"
        s = Simulation(o)
        w = s.world
        for _ in range(200):
            w.step(((0,0),(0,0)))
        nav = w.suites[0].nav_odom.pose
        raw = w.estimates[0].pose
        for _ in range(400):
            w.step(((0,0),(0,0)))
        self.assertTrue(w.suites[0].recovery.stationary)
        self.assertEqual(w.suites[0].nav_odom.pose,nav)
        self.assertGreater(abs(w.estimates[0].pose[2]-raw[2]),.002)

    def test_refuse_lost_heading_and_select_correct_mirror(self):
        sim = Simulation(settings(CENTER_REFERENCE))
        r = sim.world.suites[0].recovery
        pose = (1500,1000,0)
        r.tracker.anchor = WallFix(1,pose,None,1.,0.,"ok"),pose
        frame = ScanSample(1.1,1.1,(),(1.05,1.1))
        opposite = WallFix(1.1,(1500,1000,math.pi),None,1.,0.,"ok")
        with patch.object(r.tracker.locator,"locate",return_value=opposite):
            fix = r.center_match(frame,(),pose)
            self.assertAlmostEqual(fix.pose[2],0)
            self.assertEqual(len(r.branches),2)
            r.last_bad_feedback = 1.15
            rejected = r.center_match(ScanSample(1.2,1.2,(),(1.2,)),(),pose)
            self.assertIsNone(rejected)
            self.assertEqual(r.center_state,"motion_uncertain")
            self.assertEqual(r.tracker.anchor[0].time,1.1)

    def test_new_replay_preserves_diagnostics(self):
        o = settings(CENTER_REFERENCE)
        o["scene"] = dict(pieces=[],poses=[[1205,1000,0],[2600,1600,3.14]])
        sim = Simulation(o)
        stream = io.StringIO()
        execute(sim,320,stream=stream)
        stream.seek(0)
        meta = json.loads(next(stream))
        self.assertEqual(header(sim)["software"],"2.3.4a")
        replay = Simulation(meta["options"],meta["seed"],replay=True)
        execute(replay,0,recorded=inputs(stream))
        self.assertEqual(replay.world.observation(0).recovery_status,sim.world.observation(0).recovery_status)
