import io
import json
import math
import unittest
from dataclasses import fields, replace

from piece_map import CameraFrame, PieceMap, PieceObservation
from sil import execute, inputs
from sil_core import Simulation, VISION_REFERENCE, settings


def scenario(pieces, camera=None, other=(2500,1500,math.pi), obstacles=()):
    o = settings(VISION_REFERENCE)
    o["teams"][0]["camera"].update(camera or {})
    o["scene"] = dict(poses=[[500,500,0],list(other)],pieces=pieces,obstacles=list(obstacles))
    return o


class VisionTests(unittest.TestCase):
    def test_visibility_range_mount_and_interface(self):
        o = scenario([[0,0,658,500],[1,1,900,750],[0,2,750,850],[1,3,1900,300]],
                     dict(near_mm=170,far_mm=1000))
        s = Simulation(o)
        frame = s.world.cameras[0].pending[0]
        self.assertEqual([(p.team,p.kind,p.forward_mm,p.lateral_mm) for p in frame.pieces],
                         [(1,1,400,250)])
        self.assertEqual({f.name for f in fields(frame.pieces[0])},
                         {"team","kind","forward_mm","lateral_mm","confidence","timestamp"})
        self.assertIsNone(s.world.cameras[1])
        o["teams"][0]["camera"].update(yaw_deg=90,forward_mm=20,lateral_mm=15)
        self.assertIn(2,[p.kind for p in Simulation(o).world.cameras[0].pending[0].pieces])

    def test_occlusion_disk_vehicle_push_plate(self):
        for pieces, other, expected in [
            ([[0,1,850,500],[0,2,1150,500]],(2500,1500,0),[1,2]),
            ([[0,2,1150,500]],(840,500,0),[])]:
            w = Simulation(scenario(pieces,other=other)).world
            self.assertEqual(sorted(p.kind for p in w.cameras[0].pending[0].pieces),expected)
        # Earlier recordings used the front disc as an opaque obstacle.
        aligned = scenario([[0,1,850,500],[0,2,1150,500]])
        old = Simulation(aligned,replay=True).world.cameras[0].pending[0]
        self.assertEqual([p.kind for p in old.pieces],[1])
        o = scenario([[0,2,1150,500]])
        o["teams"][0]["vehicle"] = {"bumper":"u","bumper_depth":25}
        w = Simulation(o).world
        self.assertEqual([p.kind for p in w.cameras[0].pending[0].pieces],[2])
        # The original recording format predates the camera-model flag.
        legacy = Simulation(o,replay=True).world
        self.assertFalse(legacy.cameras[0].pending[0].pieces)

        # The sight line passes through the opponent's protruding rail only.
        o = scenario([[0,2,1150,500]],other=(850,650,-math.pi/2))
        o["teams"][1]["vehicle"] = {"bumper":"u","bumper_depth":60}
        w = Simulation(o).world
        self.assertEqual([p.kind for p in w.cameras[0].pending[0].pieces],[2])

    def test_locked_piece_stays_visible_behind_another_piece(self):
        for team in (0,1):
            sim = Simulation(scenario([[0,2,1150,500],[team,2,850,950]]))
            world = sim.world
            sim.start_push(0)
            job = sim.motions[0]
            memory = PieceMap()
            obs = world.observation(0)
            def sample(now):
                frame = world.cameras[0].capture(world,0,now)
                memory.observe(frame,(500,500,0),now)
                return replace(obs,time=now,camera=frame,piece_tracks=tuple(memory.tracks.values()))
            first = sample(0)
            self.assertEqual(len(first.piece_tracks),1)
            job.selected = first.piece_tracks[0].track_id
            self.assertEqual(job.observe(first).forward_mm,650)
            front = world.pieces[1][2]
            front.position = (850,500)
            world.space.reindex_shapes_for_body(front)
            aligned = sample(.05)
            self.assertEqual(len(aligned.camera.pieces),2)
            self.assertEqual(job.observe(aligned).forward_mm,650)
            self.assertEqual(job.selected,first.piece_tracks[0].track_id)

    def test_loss_and_wrong_kind(self):
        for opts in [dict(miss_probability=1),dict(wrong_kind_probability=1)]:
            w = Simulation(scenario([[1,5,930,630]],opts)).world
            pieces = w.cameras[0].pending[0].pieces
            if "miss_probability" in opts:
                self.assertEqual(pieces,())
            else:
                self.assertEqual(pieces[0].team,1)
                self.assertNotEqual(pieces[0].kind,5)

    def test_capture_pose_on_turn_and_latency(self):
        s = Simulation(scenario([[0,0,1100,620]],dict(delay_s=.23)))
        s.start_motion(0,[dict(kind="rotate_by",angle=75)])
        history = {}
        tested = False
        for _ in range(300):
            obs = s.world.observation(0)
            history[obs.time] = obs.navigation_pose
            if obs.time < .23:
                self.assertIsNone(obs.camera)
            if obs.camera and obs.camera.pieces and obs.piece_tracks:
                frame = obs.camera
                t = obs.piece_tracks[0]
                if t.timestamp == frame.timestamp:
                    x,y,h = history[t.timestamp]
                    p = frame.pieces[0]
                    self.assertAlmostEqual(t.x,x+math.cos(h)*p.forward_mm-math.sin(h)*p.lateral_mm)
                    tested |= abs(obs.navigation_pose[2]-h) > .1
            s.step()
        self.assertTrue(tested)

    def test_memory_expiry_and_unique_association(self):
        m = PieceMap()
        def frame(time, points):
            return CameraFrame(time,time,tuple(PieceObservation(1,1,x,0,1,time) for x in points))
        m.observe(frame(0,[20,140]),(0,0,0),0)
        m.observe(frame(.2,[144,25]),(0,0,0),.2)
        self.assertEqual([t.x for t in m.tracks.values()],[25,144])
        m.observe(frame(.4,[27]),None,.4)
        self.assertEqual(m.tracks[1].timestamp,.2)
        m.expire(1.21)
        self.assertFalse(m.tracks)

    def test_search_selection_reacquire_fault_and_replay(self):
        s = Simulation(scenario([[1,0,980,650],[0,1,1300,500],[0,2,980,350]]))
        s.start_search(0,1)
        stream = io.StringIO()
        execute(s,100,stream=stream)
        job = s.motions[0]
        target = s.world.piece_maps[0].tracks[job.selected]
        self.assertEqual(target.team,1)
        stream.seek(0)
        meta = json.loads(next(stream))
        self.assertEqual(meta["software"],"2.3.4")
        replay = Simulation(meta["options"],meta["seed"],replay=True)
        execute(replay,0,recorded=inputs(stream))
        self.assertEqual(replay.motion_status(0),s.motion_status(0))
        obs = s.world.observation(0)
        job.update(replace(obs,piece_tracks=()),.01)
        self.assertEqual(job.phase,"reacquire")
        job.update(obs,.01)
        self.assertEqual(job.phase,"approach")
        job.update(replace(obs,localization_health="stale"),.01)
        cmd = job.update(replace(obs,time=obs.time+2.1,localization_health="stale"),.01)
        self.assertEqual((job.state,job.reason,cmd.left_pwm),("failed","localization_stale",0))
        s.start_search(0)
        s.trip(0)
        s.step()
        s.reset_fault(0)
        s.step()
        self.assertEqual(s.motions[0].state,"cancelled")
    def test_two_independent_cameras_and_search_jobs(self):
        o = scenario([[0,1,980,520],[1,3,2100,1400]])
        o["teams"][1]["camera"]["enabled"] = True
        o["teams"][1]["camera"]["hz"] = 10
        s = Simulation(o)
        s.start_search(0)
        s.start_search(1)
        for _ in range(103):
            s.step()
        for i in range(2):
            selected = s.motions[i].selected
            self.assertEqual(s.world.piece_maps[i].tracks[selected].team,i)
        self.assertNotEqual(s.world.observation(0).camera.timestamp,s.world.observation(1).camera.timestamp)
        s.cancel_motion(1)
        self.assertEqual(s.motions[0].state,"running")

    def test_empty_area_finishes(self):
        s = Simulation(scenario([]))
        s.start_search(0)
        while s.motions[0].state=="running":
            s.step()
        self.assertEqual(s.motions[0].reason,"area_exhausted")
    def test_single_piece_demo_and_dashboard(self):
        import pygame as pg
        from field_view import field_view
        from sil_view import draw_sidebar, draw_vision
        o = settings(VISION_REFERENCE)
        o.update(scene=dict(pieces=[[0,6,1350,950]]),search_test=0)
        s = Simulation(o)
        pg.font.init()
        screen, font = pg.Surface((1300,704)), pg.font.Font(None,15)
        px, draw = field_view(screen,s.world.c,font)
        while s.motions[0].state == "running":
            s.step()
        draw(s.world,0,[[],[]])
        draw_vision(screen,font,px,s.world,0,s.motion_status(0))
        draw_sidebar(screen,font,s,0,"2.3.4","test",1,60,False,"")
        self.assertEqual(s.motions[0].reason,"confirmed_standoff")

    def test_other_piece_on_approach_brakes(self):
        s = Simulation(scenario([[0,1,1300,500],[1,2,685,565]]))
        s.start_search(0)
        for _ in range(100):
            s.step()
        self.assertEqual(s.motions[0].reason,"piece_inside_braking_distance")
