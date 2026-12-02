import io
import json
import math
import unittest

from push_setup236 import configure
from sil import execute, header, inputs
from sil_core import CONTINUOUS_REFERENCE, Simulation, settings
from vehicle import bumper_points


class ExperimentSetupTests(unittest.TestCase):
    def configured(self, **changes):
        options = settings(CONTINUOUS_REFERENCE)
        configure(options,changes,seed=17)
        return options

    def test_reference_uses_actual_car_width_and_three_open_capsules(self):
        options = settings(CONTINUOUS_REFERENCE)
        options["teams"][0]["vehicle"] = {"breadth":184}
        configure(options,{"variant":"B"})
        sim = Simulation(options)
        car = sim.world.cars[0]
        nose = car.c["length"]/2
        points = [(nose+60,92),(nose,92),(nose,-92),(nose+60,-92)]
        self.assertEqual(bumper_points(car.c),points)
        self.assertEqual(len(car.rails),3)
        for rail,a,b in zip(car.rails,points,points[1:]):
            self.assertEqual((tuple(rail.a),tuple(rail.b),rail.radius),(a,b,car.c["bumper_radius"]))
        self.assertEqual(type(sim.motions[0]).__name__,"PiecePush")

    def test_envelope_and_finite_parameters(self):
        for change in ({"depth_mm":90},{"goal_speed":math.nan},{"deadband_mm":-1},{"scenario":"unknown"}):
            with self.subTest(change=change), self.assertRaises(ValueError):
                self.configured(**change)

    def test_baseline_and_new_match_share_seeded_piece_positions(self):
        layouts = []
        for variant in ("A","B"):
            sim = Simulation(self.configured(variant=variant),17)
            layouts.append([(t,k,tuple(b.position)) for t,k,b in sim.world.pieces])
        self.assertEqual(len(layouts[0]),32)
        self.assertEqual(*layouts)
        self.assertEqual(len(self.configured(scenario="few")["scene"]["pieces"]),6)

    def test_experiment_replay_contains_sensor_and_control_status(self):
        sim = Simulation(self.configured(variant="E",scenario="single"),17)
        log = io.StringIO()
        execute(sim,160,log)
        self.assertEqual(header(sim)["software"],"2.3.6")
        log.seek(0)
        meta = json.loads(next(log))
        replay = Simulation(meta["options"],meta["seed"],replay=True)
        execute(replay,0,recorded=inputs(log))
        self.assertEqual(replay.motion_status(0),json.loads(json.dumps(sim.motion_status(0))))
