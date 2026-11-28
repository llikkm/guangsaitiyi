"""Exercise the actuator gate at actual control and motor task boundaries."""
import io
import json
from unittest import TestCase
from unittest.mock import Mock

from imu_sensor import sample_from_raw, imu_defaults
from robot_api import MotorCommand, WheelSpeed, sample_health
from sil import execute, inputs
from sil_core import CONTROL_REFERENCE, Simulation, settings


class ReliabilityTests(TestCase):
    def sim(self):
        o = settings(CONTROL_REFERENCE)
        o["safety"]["command_timeout_s"] = .035
        o["config"]["motor_hz"] = 20
        return Simulation(o)

    def test_manual_deadline_between_motor_ticks(self):
        sim = self.sim()
        sim.manual[0] = MotorCommand(.6,.6)
        for _ in range(7):
            sim.step()
        self.assertEqual(sim.world.cars[0].duty, (.6,.6))
        row = sim.step()
        self.assertEqual(row["safety_events"][0][-1]["reason"], "command_timeout")
        self.assertEqual(sim.world.cars[0].duty, (0.,0.))
        for _ in range(10):
            sim.manual[0] = MotorCommand(.9,.9)
            sim.step()
        self.assertEqual(sim.supervisors[0].state, "fault")

    def test_fault_replay_without_controller_and_operator_reset(self):
        sim = self.sim()
        def inject(w):
            if w.elapsed == 3: sim.trip(0)
            if w.elapsed == 12: sim.reset_fault(0)
            if 4 <= w.elapsed <= 12: self.assertEqual(sim.pwm[0], (0.,0.))
        log = io.StringIO()
        execute(sim, 30, stream=log, on_step=inject)
        self.assertEqual(sim.supervisors[0].state, "active")
        log.seek(0)
        meta = json.loads(next(log))
        other = Simulation(meta["options"], meta["seed"], replay=True)
        execute(other, 30, recorded=inputs(log))
        self.assertEqual(other.world.observation(0), sim.world.observation(0))
        self.assertEqual(other.supervisors[0].state, sim.supervisors[0].state)

    def test_illegal_commands_and_callback_exceptions(self):
        for fn, reason in [(lambda *_: WheelSpeed(float("nan"),0),"invalid_command"),
                           (lambda *_: WheelSpeed(501,501),"invalid_command"),
                           (lambda *_: object(),"invalid_command"),
                           (lambda *_: 1/0,"controller_control_hz:ZeroDivisionError")]:
            sim = self.sim()
            sim.controllers[0].update = fn
            sim.step()
            self.assertEqual(sim.supervisors[0].reason, reason)
            self.assertEqual(sim.pwm[0], (0.,0.))
            self.assertNotEqual(sim.supervisors[1].state, "fault")

    def test_plan_failure_and_normal_stop(self):
        sim = self.sim()
        sim.controllers[0].plan = Mock(side_effect=RuntimeError())
        sim.step()
        self.assertEqual(sim.supervisors[0].reason, "controller_navigation_hz:RuntimeError")
        sim.reset_fault(0)
        sim.manual[0] = MotorCommand(0,0)
        sim.step()
        sim.manual[0] = MotorCommand(0,0)
        sim.step()
        self.assertEqual(sim.supervisors[0].reason, "normal_stop")
        sim.manual[0] = WheelSpeed(80,80)
        sim.step()
        sim.step()
        self.assertEqual(sim.supervisors[0].state, "active")

    def test_no_first_command_and_emergency_api(self):
        sim = self.sim()
        sim.controllers[0].update = lambda *_: None
        for _ in range(9): sim.step()
        self.assertEqual(sim.supervisors[0].reason, "command_timeout")
        sim.controllers[1].update = lambda robot,dt: robot.emergency_stop()
        sim.step()
        sim.step()
        self.assertEqual(sim.supervisors[1].reason, "emergency_stop")

    def test_old_fix_keeps_its_own_time_when_frames_disappear(self):
        o = settings(CONTROL_REFERENCE)
        o["sensors"]["mode"] = "Nominal"
        w = Simulation(o).world
        self.assertEqual(w.observation(0).imu_health.state, "missing")
        for _ in range(50): w.step([(0,0)]*2)
        obs = w.observation(0)
        self.assertEqual(obs.localization_health, "fresh")
        w.suites[0].lidar.frame_loss = 1.
        for _ in range(5): w.step([(0,0)]*2)  # Deliver the last in-flight frame.
        stamp = w.observation(0).last_valid_fix_time
        for _ in range(100): w.step([(0,0)]*2)
        obs = w.observation(0)
        self.assertEqual(obs.last_valid_fix_time, stamp)
        self.assertEqual(obs.navigation_time, obs.time)
        self.assertAlmostEqual(obs.localization_age_s, obs.time-stamp)
        self.assertEqual(obs.localization_health, "stale")
        self.assertEqual(obs.lidar_health.state, "stale")
        self.assertEqual(obs.encoder_health.state, "fresh")

    def test_click_navigation_end_and_reset_in_driver_window(self):
        import pygame as pg
        from unittest.mock import patch
        from sil_view import watch
        sim = self.sim()
        sim.manual[0] = MotorCommand(0,0)
        seen = []
        sequence = [(pg.MOUSEBUTTONDOWN, dict(button=1,pos=(360,450))),
                    (pg.KEYDOWN, dict(key=pg.K_END)), (pg.KEYDOWN,dict(key=pg.K_r))]
        def advance():
            if len(seen) >= 4:
                return False
            sim.step()
            seen.append((sim.supervisors[0].state, sim.supervisors[0].reason))
            return True
        real_flip = pg.display.flip
        def flip():
            real_flip()
            if sequence:
                event, fields = sequence.pop(0)
                pg.event.post(pg.event.Event(event, **fields))
        class Clock:
            def tick(self, _fps): return 5
        with patch.object(pg.time,"Clock",return_value=Clock()), patch.object(pg.display,"flip",side_effect=flip):
            # Allow the navigation command to be serviced on each physics step.
            sim.world.schedule.ratios["control_hz"] = (1,1)
            watch(sim, advance, 1)
        self.assertIn(("active","command"), seen)
        self.assertIn(("fault","emergency_stop"), seen)
        self.assertEqual(seen[-1], ("stopped","operator_reset"))

    def test_simulated_clipped_axis_is_flagged(self):
        o = settings(CONTROL_REFERENCE)
        o["sensors"]["mode"] = "Nominal"
        w = Simulation(o).world
        car = w.cars[0]
        car.body.angular_velocity = 20.
        packet = w.suites[0].imu.sample(car,.01,.01)
        self.assertTrue(packet.gyro_saturated[2])
        self.assertTrue(packet.saturated)

    def test_real_imu_clipping(self):
        row = dict(t_sample_us=100, gx_raw=-32768, gy_raw=0, gz_raw=32767,
                   ax_raw=0, ay_raw=32767, az_raw=0)
        sample = sample_from_raw(row, imu_defaults())
        self.assertEqual(sample.gyro_saturated, (True,False,True))
        self.assertEqual(sample.accel_saturated, (False,True,False))
        self.assertEqual(sample_health(.01, sample.time,.03,sample.saturated).state,"saturated")
