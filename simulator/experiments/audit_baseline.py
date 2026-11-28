"""Reproduce matched PWM cases and ages at control reads on the V2.2.3 model."""
from pathlib import Path
import statistics
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot_api import MotorCommand
from sil_core import Simulation, SENSOR_REFERENCE, settings


def main():
    for x in (300., 2600.):
        o = settings(SENSOR_REFERENCE)
        o["scene"] = dict(poses=[[x, 500, 0], [400, 1700, 3.14]], pieces=[])
        sim = Simulation(o)
        sim.manual[0] = MotorCommand(.55, .55)
        for _ in range(600):
            sim.step()
        w = sim.world
        print("x0, PWM, body, encoder, wheel mm/s:", x, .55, w.cars[0].body.velocity.length,
              w.measured_speed[0][0], w.cars[0].speed[0])
    for model in ("fast", "dense"):
        o = settings(SENSOR_REFERENCE)
        o["sensors"]["mode"] = "Nominal"
        o["sensors"]["lidar"]["lidar_model"] = model
        sim = Simulation(o)
        ages, imu, enc = [], [], []
        for _ in range(800):
            w = sim.world
            if w.schedule.due("control_hz", w.elapsed):
                obs = w.observation(0)
                if obs.imu_sample: imu.append(1000*(obs.time-obs.imu_time))
                if obs.encoder_sample: enc.append(1000*(obs.time-obs.encoder_time))
                if obs.lidar_sample:
                    ages.append(1000 * (obs.time - obs.lidar_time))
            sim.step()
        print(model, len(ages), "median/max age ms:", statistics.median(ages), max(ages), "imu/enc max:", max(imu), max(enc))


if __name__ == "__main__":
    main()
