"""Run independent straight-line wheel speed steps with the production drivetrain and PI."""
import csv
import math
import sys
from collections import deque
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import pymunk
from dynamics import DynamicCar, vehicle_config
from encoder_sensor import EncoderSample
from sil_core import SENSOR_REFERENCE, SpeedLoop, settings
from units import counts_to_travel, ENGINE_FORCE_PER_N


def run(target=300, mass=1.2, friction=0.72, load=0, delay_ms=0, seconds=12):
    options = settings(SENSOR_REFERENCE)
    c, motors = vehicle_config(options["config"], options["teams"][0], options["dynamics"], 0)
    c.update(mass=mass, tire_mu=friction, speed_integral_limit=500.)
    space = pymunk.Space()
    car = DynamicCar(space, c, 0, motors)
    loops = [SpeedLoop(), SpeedLoop()]
    dt = 1 / c["rate"]
    period_ticks = c["rate"] // c["encoder_hz"]
    previous = EncoderSample.from_wheels(car, 0., 0.)
    pending = deque()
    measured = [0., 0.]
    trace = []
    for tick in range(round(seconds / dt)):
        now = tick * dt
        if tick and tick % period_ticks == 0:
            sample = EncoderSample.from_wheels(car, now, delay_ms / 1000)
            pending.append(sample)
        while pending and pending[0].available_time <= now + 1e-10:
            arrived = pending.popleft()
            measured = [counts_to_travel(n, c["wheel"], c["counts"]) / (arrived.time - previous.time)
                        for n in arrived.travel_delta(previous)]
            previous = arrived
        if tick % period_ticks == 0:
            car.duty = tuple(loop.update(target, v, period_ticks * dt, c, full)
                             for loop, v, full in zip(loops, measured, car.free_speeds))
        car.integrate(dt)
        # A tether means a constant opposing force once moving (zero at rest).
        vx = car.body.velocity.x
        if load and vx:
            force = min(load * ENGINE_FORCE_PER_N, abs(vx) * car.body.mass / dt)
            car.body.apply_force_at_world_point((-math.copysign(force, vx), 0), car.body.position)
        space.step(dt)
        trace.append((now + dt, sum(car.speed) / 2, car.body.velocity.x, measured[0],
                      car.duty[0], loops[0].integral))
    return trace


def metrics(rows, target):
    direction = math.copysign(1, target)
    def crossing(fraction):
        return next((t for t, v, *_ in rows if v * direction >= abs(target) * fraction), math.nan)
    last_outside = max((i for i, row in enumerate(rows) if
                        abs(row[1] - target) > max(5., abs(target) * .05)), default=-1)
    settled = rows[last_outside + 1][0] if last_outside + 1 < len(rows) else math.nan
    if rows[-1][0] - settled < .5:
        settled = math.nan
    end = [row for row in rows if row[0] > rows[-1][0] - 1]
    def avg(i):
        return sum(row[i] for row in end) / len(end)
    return dict(rise_s=crossing(.9) - crossing(.1), settle_s=settled,
                overshoot_pct=max(0., max(direction*r[1] for r in rows)/abs(target)-1)*100,
                wheel_mm_s=avg(1), chassis_mm_s=avg(2), enc_mm_s=avg(3),
                pwm=avg(4), max_integral_mm=max(abs(r[5]) for r in rows))


CASES = {
    "slow": dict(target=80), "reference": {}, "fast": dict(target=500),
    "reverse": dict(target=-300), "light": dict(mass=.65), "heavy": dict(mass=2.3),
    "slick": dict(friction=.12), "load_1N": dict(load=1.),
    "heavy_load_3N": dict(load=3.), "delay_40ms": dict(delay_ms=40),
    "slick_loaded": dict(friction=.12, load=2.),
    "long_120s": dict(seconds=120, mass=2.3, delay_ms=40, load=1.),
}


def main():
    directory = Path(__file__).parent
    summary = []
    traces = {}
    for name, overrides in CASES.items():
        target = overrides.get("target", 300)
        rows = run(**overrides)
        traces[name] = (target, rows)
        summary.append({"case": name, **{k: round(v, 4) for k,v in metrics(rows, target).items()}})
    with (directory / "pi_response.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=summary[0])
        writer.writeheader()
        writer.writerows(summary)
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(2, 2, figsize=(9, 6), constrained_layout=True)
    for ax, names, window in zip(axes.flat,
            [("slow","reference","fast"),("light","heavy","delay_40ms"),
             ("load_1N","heavy_load_3N","slick_loaded"),("long_120s",)], [4,3,8,120]):
        for name in names:
            target, rows = traces[name]
            ax.plot([r[0] for r in rows], [r[1] for r in rows], label=name)
            ax.axhline(target, color="grey", linestyle=":", linewidth=.8)
            if name == "slick_loaded":
                ax.plot([r[0] for r in rows], [r[2] for r in rows], "--", label="slick_loaded body")
        ax.set(xlim=(0, window), xlabel="Time (s)", ylabel="Speed (mm/s)")
        ax.legend(fontsize="small")
        ax.grid(alpha=.2)
    fig.savefig(directory / "pi_response.png", dpi=130)
    plt.close(fig)


if __name__ == "__main__":
    main()
