"""Run paired dense-scan experiments. Launch with python simulator/experiments/dense_compare.py."""
from array import array
import argparse
import csv
import hashlib
import math
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

from sil_core import Simulation, settings


SEEDS = (17, 42, 73)
START, RELEASE, BRAKE, END = .35, 1.75, 2.50, 3.10
SCENES = {
    "straight": ((650., 900., 0.), .72),
    "wall_spin": ((2750., 900., 0.), .72),
    "low_adhesion": ((650., 900., 0.), .035),
}
POSITION_LIMIT, YAW_LIMIT = 20., 2.


def run(scene, seed, method):
    options = settings(HERE.parent / "v231.toml")
    pose, mu = SCENES[scene]
    options["scene"] = dict(poses=[pose, (2500., 1700., math.pi)], pieces=[])
    options["teams"][0]["vehicle"] = {"tire_mu": mu}
    options["sensors"]["mode"] = "Nominal"
    options["sensors"]["lidar"].update(lidar_model="dense", motion_compensation=method)
    w = Simulation(options, seed, replay=True).world
    rate = w.c["rate"]
    digest = hashlib.sha256()
    rows, slips = [], []
    for tick in range(round(END*rate)):
        t = tick/rate
        pwm = .85 if START <= t < RELEASE else -.45 if RELEASE <= t < BRAKE else 0.
        w.step(((pwm, pwm), (0., 0.)))
        car = w.cars[0]
        suite = w.suites[0]
        digest.update(array("d", [*w.counts[0], w.gyros[0], pwm,pwm]).tobytes())
        if START <= t < RELEASE:
            slips.append(max(abs(wheel.slip) for wheel in car.wheels)*1000)
        if suite.delivery_tick != w.elapsed:
            continue
        scan = suite.scan
        truth = w.scan_poses[0]
        digest.update(array("d", [scan.time, scan.available_time, *truth, *scan.times]
                            ).tobytes())
        digest.update(array("d", (v for angle,r in scan.beams for v in (angle,-1. if r is None else r))).tobytes())
        fix = w.wall_fixes[0]
        pos = math.dist(truth[:2], fix.pose[:2]) if fix.pose else None
        yaw = abs(math.degrees(math.remainder(fix.pose[2]-truth[2], math.tau))) if fix.pose else None
        phase = "settle" if scan.time < START else "drive" if scan.time < RELEASE else "reverse" if scan.time < BRAKE else "brake"
        rows.append(dict(scene=scene, seed=seed, method=method, phase=phase, time_s=scan.time,
                         delivered_s=w.elapsed/rate, truth_x_mm=truth[0], truth_y_mm=truth[1], truth_yaw_rad=truth[2],
                         status=fix.status, position_mm=pos, yaw_deg=yaw,
                         accurate=pos is not None and pos <= POSITION_LIMIT and yaw <= YAW_LIMIT))
    return rows, digest.hexdigest(), max(slips)


def recovery(rows):
    """Delay to confirmation, counted only if last drive frame was inaccurate."""
    drive = [r for r in rows if r["phase"] == "drive"]
    if drive[-1]["accurate"]:
        return "already_accurate", None
    last = False
    for r in rows:
        if r["phase"] not in ("reverse", "brake"):
            continue
        if last and r["accurate"]:
            return "recovered", r["delivered_s"]-RELEASE
        last = r["accurate"]
    return "unrecovered", None


def percentile(values, q):
    if not values: return None
    values = sorted(values)
    p = (len(values)-1)*q
    return values[int(p)] + (p%1)*(values[math.ceil(p)]-values[int(p)])


def dump(path, rows):
    with path.open("w", newline="", encoding="utf-8") as output:
        writer = csv.DictWriter(output, rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=HERE)
    args = parser.parse_args()
    args.output.mkdir(exist_ok=True, parents=True)
    all_rows, paired = [], []
    for scene in SCENES:
        for seed in SEEDS:
            previous = None
            for method in ("off", "odometry"):
                rows, digest, slip = run(scene,seed,method)
                if previous is not None and digest != previous:
                    raise RuntimeError(f"Paired inputs differ for {scene} seed {seed}")
                previous = digest
                all_rows.extend(rows)
                state, latency = recovery(rows)
                drive = [r for r in rows if r["phase"]=="drive"]
                paired.append(dict(scene=scene,seed=seed,method=method,sha256=digest,
                                   peak_drive_slip_mm_s=slip,drive_inaccurate=sum(not r["accurate"] for r in drive),
                                   recovery=state, recovery_s=latency))
            print(scene,seed,flush=True)
    summary = []
    for scene in SCENES:
        for method in ("off","odometry"):
            frames = [r for r in all_rows if (r["scene"],r["method"],r["phase"])==(scene,method,"drive")]
            accepted = [r for r in frames if r["position_mm"] is not None]
            trials = [r for r in paired if (r["scene"],r["method"])==(scene,method)]
            waits = [r["recovery_s"] for r in trials if r["recovery_s"] is not None]
            summary.append(dict(scene=scene,method=method,drive_frames=len(frames),
                                accepted=len(accepted),accepted_pct=100*len(accepted)/len(frames),
                                accurate=sum(r["accurate"] for r in frames),
                                accurate_pct=100*sum(r["accurate"] for r in frames)/len(frames),
                                pos_p50_mm=percentile([r["position_mm"] for r in accepted],.5),
                                pos_p95_mm=percentile([r["position_mm"] for r in accepted],.95),
                                yaw_p50_deg=percentile([r["yaw_deg"] for r in accepted],.5),
                                yaw_p95_deg=percentile([r["yaw_deg"] for r in accepted],.95),
                                already_accurate=sum(r["recovery"]=="already_accurate" for r in trials),
                                recovered=len(waits),unrecovered=sum(r["recovery"]=="unrecovered" for r in trials),
                                max_recovery_s=max(waits,default=None)))
    dump(args.output/"dense_frames.csv",all_rows)
    dump(args.output/"dense_trials.csv",paired)
    dump(args.output/"dense_summary.csv",summary)


if __name__ == "__main__":
    main()
