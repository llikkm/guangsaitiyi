"""Manual control and localization recovery regressions."""
import math
import unittest
from dataclasses import replace
from unittest.mock import patch

from relocalization import Recovery
from robot_api import MotorCommand, ScanSample
from sil_core import settings, Simulation, VISION_REFERENCE
from sil_view import click_drive
from wall_localization import WallFix, WallTracker, RectangleLocator


class ManualRecoveryTests(unittest.TestCase):
    def test_camera_is_rigid_even_with_wrong_nav(self):
        sim = Simulation(settings(VISION_REFERENCE))
        w = sim.world
        car, camera = w.cars[0], w.cameras[0]
        car.body.position = (850, 700)
        car.body.angle = .75
        obs = replace(w.observation(0), corrected_pose=(1700,1300,2.4), localization_health="stale")
        with patch.object(w,"observation",return_value=obs):
            origin, axis = camera.mount_pose(car)
            self.assertEqual(tuple(origin),(850,700))
            self.assertEqual(axis,.75)
            self.assertEqual(click_drive(obs,(900,800),car.c,True)[:2],(MotorCommand(0,0),True))

    def test_scan_chain_rejects_mirror_gap_and_center(self):
        origin = (520,700,0)
        tracker = WallTracker(RectangleLocator(3000,2000))
        def fix(t,p):
            return WallFix(t,p,None,1.,0.,"ok")
        def scan(t):
            return ScanSample(t,t,(),(t-.05,t))
        def recovering(pose):
            tracker.anchor = fix(0,pose), pose
            r = Recovery(tracker, True, True)
            r.request(0,"gyro_saturated")
            return r
        for p, start, expected in [(origin,.1,True), (origin,.5,False), ((1500,1000,0),.1,False)]:
            r = recovering(p)
            for i in range(3):
                t = start+i*.1
                with patch.object(tracker.locator,"locate",return_value=fix(t,p)):
                    result = r.follow_scans(scan(t),(),p)
            self.assertEqual(result is not None,expected)
        r = recovering(origin)
        mirror = (2480,1300,math.pi)
        for t in (.1,.2,.3):
            with patch.object(tracker.locator,"locate",return_value=fix(t,mirror)):
                self.assertIsNone(r.follow_scans(scan(t),(),origin))
        self.assertEqual(tracker.anchor[0].time,0)

    def test_saturation_resets_clean_scan_confirmation(self):
        p = (900,500,0)
        tracker = WallTracker(RectangleLocator(3000,2000))
        tracker.anchor = WallFix(0,p,None,1.,0.,"ok"),p
        r = Recovery(tracker,True,True)
        r.request(0,"gyro_saturated")
        for i in range(1,7):
            t = i/10
            if i == 3:
                r.observe(t,(60,60),5,True,True,.01)
            with patch.object(tracker.locator,"locate",return_value=WallFix(t,p,None,1.,0.,"ok")):
                result = r.follow_scans(ScanSample(t,t,(),(t-.09,t)),(),p)
            self.assertEqual(result is not None,i==6)
