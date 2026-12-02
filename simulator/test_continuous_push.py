"""Mission-level tests with the same controller and sensors used by the workbench."""
import math
import unittest
from dataclasses import replace

from piece_map import CameraFrame, PieceObservation, PieceTrack
from push_setup236 import configure
from sil_core import CONTINUOUS_REFERENCE, Simulation, settings


def simulation(strategy="gain", duration=60):
    options = settings(CONTINUOUS_REFERENCE)
    options["scene"] = dict(poses=[[1250,1000,math.pi],[2600,1600,math.pi]],
                            pieces=[[0,2,800,1000],[0,3,1600,1450]])
    configure(options,dict(variant="E",scenario="custom",strategy=strategy,duration_s=duration),0,4)
    return Simulation(options,4)


def frame(obs, stamp, pieces):
    tracks = []
    for tid, team, kind, x, y in pieces:
        raw = PieceObservation(team,kind,300,0,.95,stamp)
        tracks.append(PieceTrack(tid,team,kind,x,y,stamp,raw))
    return replace(obs,time=stamp,camera=CameraFrame(stamp,stamp,tuple(t.observation for t in tracks)),
                   piece_tracks=tuple(tracks))


class MissionTests(unittest.TestCase):
    def test_two_goals_without_restarting(self):
        sim = simulation()
        job = sim.motions[0]
        for _ in range(46*sim.world.c["rate"]):
            sim.step()
            if job.counts["completed_tasks"] == 2:
                break
        data = job.status()
        self.assertEqual(data["completed_tasks"],2,job.events)
        self.assertEqual(sim.world.match.scores[0],5)
        self.assertEqual(data["progress"],2)
        self.assertEqual(data["state"],"running")
        self.assertGreater(data["stage_seconds"]["PUSH"],0)

    def test_history_recognizes_scored_track_and_reopens_it_on_displacement(self):
        sim = simulation()
        obs = sim.world.observation(0)
        job = sim.motions[0]
        def observe(t,tid,x):
            job.now = t
            job._remember(frame(obs,t,[(tid,0,2,x,1000)]))
        observe(1.,11,320.)
        job.memory[1].state = "scored"
        observe(4.,13,325.)
        self.assertEqual(len(job.memory),1)
        self.assertEqual(job.memory[1].state,"scored")
        observe(4.1,13,390.)
        self.assertEqual(job.memory[1].state,"available")
        self.assertEqual(job.events[-1]["event"],"score_lost")

    def test_strategy_ranks_all_own_tracks_and_skips_failed_target(self):
        sim = simulation(strategy="value")
        obs = sim.world.observation(0)
        job = sim.motions[0]
        job.now = 1
        obs = frame(obs,1,[(17,0,6,900,1000),(2,0,0,1600,1500),(5,1,3,700,1200)])
        job._remember(obs)
        job._rank((1000,1000,math.pi))
        self.assertEqual([r["track_id"] for r in job.queue],[2,17])
        job.strategy = "nearest"
        job._rank((1000,1000,math.pi))
        self.assertEqual([r["track_id"] for r in job.queue],[17,2])
        for _ in range(2):
            job._select(obs,job.queue[0])
            locked = job.active
            job.job.fail("blocked_push_channel")
            job._finish_attempt(obs)
            job.now += 3
            job._rank((1000,1000,math.pi))
        self.assertEqual(job.memory[locked].state,"skipped")
        self.assertEqual([r["track_id"] for r in job.queue],[2])

    def test_deadline_stops_drive(self):
        sim = simulation(duration=1.)
        for _ in range(sim.world.c["rate"]*2):
            sim.step()
        data = sim.motions[0].status()
        self.assertEqual((data["state"],data["reason"]),("completed","time_limit"))
