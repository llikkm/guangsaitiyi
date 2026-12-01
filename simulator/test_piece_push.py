import io
import json
import math
import unittest
from dataclasses import replace

from piece_map import CameraFrame, PieceMap, PieceObservation, PieceTrack
from piece_push import clearance
from sil import execute, inputs
from sil_core import configure_push_test, PUSH_REFERENCE, Simulation, settings


def live():
    options=settings(PUSH_REFERENCE)
    options["scene"]=dict(poses=[[1100,1000,math.pi],[2600,1600,math.pi]],
                          pieces=[[0,2,800,1000]])
    configure_push_test(options,0,4)
    return Simulation(options,4)


class PushTests(unittest.TestCase):
    def test_alignment_keeps_locked_piece_when_another_enters_view(self):
        sim=live()
        for _ in range(50): sim.step()
        obs=sim.world.observation(0)
        job=sim.motions[0]
        memory=PieceMap()
        def sample(time, offsets):
            pieces=tuple(PieceObservation(0,2,270,y,1,time) for y in offsets)
            frame=CameraFrame(time,time,pieces)
            memory.observe(frame,obs.navigation_pose,time)
            return replace(obs,time=time,camera=frame,piece_tracks=tuple(memory.tracks.values()))
        now=obs.time
        first=sample(now,[0])
        job.selected=1
        self.assertEqual(job.observe(first).lateral_mm,0)
        job.change("ALIGN",now)
        job.goal=(job.point[0]+500*math.cos(obs.navigation_pose[2]),
                  job.point[1]+500*math.sin(obs.navigation_pose[2]))
        job.update(sample(now+.05,[85,0]),.01)
        self.assertEqual((job.phase,job.selected,job.lateral),("PUSH",1,0))
        self.assertIsNone(job.observe(sample(now+.1,[85])))
        # After the blind-push window, the other visible piece cannot keep the car moving.
        job.update(sample(now+.4,[85]),.01)
        self.assertEqual(job.phase,"REACQUIRE")
        job.update(sample(now+9,[85,95]),.01)
        self.assertEqual((job.state,job.reason),("failed","locked_target_lost"))

    def test_ring_route_and_impossible_wall(self):
        task=live().motions[0]
        task.point=(1500,1000)
        start=(800,1000)
        path=task.route(start)
        self.assertGreater(len(path),1)
        for a,b in zip([start]+path,path):
            self.assertTrue(task.inside(b))
            self.assertGreaterEqual(clearance(a,b,task.point),task.body_radius+task.radius+40)
        task.point=(2950,1000)
        self.assertFalse(task.route(start))

    def test_success_through_existing_safety_and_replay(self):
        import pygame as pg
        from field_view import field_view
        from sil_view import draw_sidebar, draw_vision
        sim=live()
        log=io.StringIO()
        execute(sim,4000,stream=log)
        self.assertEqual(sim.motions[0].reason,"visually_confirmed_goal")
        self.assertGreater(sim.world.match.scores[0],0)
        log.seek(0)
        h=json.loads(next(log))
        self.assertEqual(h["software"],"2.3.5")
        replay=Simulation(h["options"],h["seed"],replay=True)
        execute(replay,0,recorded=inputs(log))
        self.assertEqual(json.loads(json.dumps(sim.motion_status(0))),replay.motion_status(0))
        pg.font.init()
        font=pg.font.Font(None,15)
        surface=pg.Surface((1300,704))
        px,draw=field_view(surface,replay.world.c,font)
        draw(replay.world,0,[[],[]])
        draw_vision(surface,font,px,replay.world,0,replay.motion_status(0))
        draw_sidebar(surface,font,replay,0,"2.3.5","replay",1,60,False,"")

    def test_confirmation_requires_distinct_observations_and_clear_lines(self):
        sim=live()
        for _ in range(50): sim.step()
        job=sim.motions[0]
        self.assertFalse(job.in_goal((job.radius,1000)))
        self.assertFalse(job.in_goal((200,700+job.radius)))
        self.assertFalse(job.in_goal((job.depth-job.radius,1000)))
        job.selected=7
        job.point=(250,1000)
        o=sim.world.observation(0)
        job.begin_verify(o)
        def frame(t):
            p=PieceObservation(0,2,150,0,1,t)
            track=PieceTrack(7,0,2,250,1000,t)
            return replace(o,time=t,camera=CameraFrame(t,t,(p,)),piece_tracks=(track,))
        for _ in range(6): job.update(frame(o.time+.4),.01)
        self.assertEqual(job.verify_count,1)
        job.update(replace(o,time=o.time+.5,camera=None,piece_tracks=()),.01)
        self.assertEqual(job.state,"running")
        job.update(frame(o.time+.6),.01)
        job.update(frame(o.time+.7),.01)
        self.assertEqual(job.state,"completed")

    def test_blind_distance_and_latched_stop(self):
        sim=live()
        for _ in range(30): sim.step()
        o=sim.world.observation(0)
        job=sim.motions[0]
        job.phase="PUSH"
        job.last_seen=o.time-.2
        job.seen_from=(o.navigation_pose[0]-30,o.navigation_pose[1])
        job.point=(800,1000)
        cmd=job.update(replace(o,camera=None,piece_tracks=()),.01)
        self.assertEqual((cmd.left_pwm,cmd.right_pwm),(0,0))
        self.assertEqual(job.phase,"REACQUIRE")
        sim.trip(0)
        sim.step()
        sim.reset_fault(0)
        sim.step()
        self.assertEqual(job.state,"cancelled")

    def test_random_or_custom_scene_and_selection(self):
        a=settings(PUSH_REFERENCE)
        b=settings(PUSH_REFERENCE)
        configure_push_test(a,0,20)
        configure_push_test(b,0,20)
        self.assertEqual(a["scene"],b["scene"])
        b["scene"]["pieces"]=[]
        with self.assertRaises(ValueError): configure_push_test(b,0,20)
