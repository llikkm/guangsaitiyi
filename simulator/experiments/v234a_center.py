"""Center-stop acceptance runs. Drive profiles are open-loop; truth is evaluation only."""
import csv
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sil_core import CENTER_REFERENCE, Simulation, settings

OUT = Path(__file__).parent
CASES = ("stop1","stop5","stop30","rotate","restart","slow","saturation","cold","slip","blackout")
HALT = (0,0)
DRIVE = (.52,.52)


def schedule(case):
    enter = [(.4,HALT),(.84,DRIVE)]
    if case == "cold":
        return [(4,HALT)]
    if case == "slow":
        return [(.4,HALT),(12,(.13,.13)),(.5,HALT)]
    if case.startswith("stop"):
        center = [(float(case[4:])+.55,HALT)]
    elif case == "restart":
        center = [(.8,HALT),(.2,DRIVE),(.8,HALT),(.2,DRIVE),(.8,HALT)]
    elif case == "slip":
        center = [(1.,(-.8,.8)),(.5,HALT)]
    elif case == "blackout":
        center = [(2.,HALT)]
    else:
        power = .99 if case == "saturation" else .23
        center = [(1.3,(-power,power)),(.8,HALT)]
    return enter + center + [(2.5,DRIVE),(1.,HALT)]


def trial(case, mode, seed=42):
    o = settings(CENTER_REFERENCE)
    o["scene"] = dict(pieces=[],poses=[[1500 if case=="cold" else 1180,1000,0],[2750,1750,0]])
    o["sensors"]["mode"] = mode
    w = Simulation(o,seed).world
    car = w.cars[0]
    suite = w.suites[0]
    original_blind = suite.lidar.blind.copy()
    clipped = center = confirmed = wrong = still = 0
    max_mm = max_deg = max_slip = 0.
    regain = pause_x = None
    release = sum(s for s,_ in schedule(case)[:-2])
    if case == "saturation":
        release = sum(s for s,_ in schedule(case)[:3])
    for j,(seconds,cmd) in enumerate(schedule(case)):
        if case == "blackout":
            suite.lidar.blind = set(range(len(suite.lidar.angles))) if j == 2 else original_blind
        if case == "slip" and j==2:
            car.c["tire_mu"] = .025
        for _ in range(round(seconds*w.c["rate"])):
            w.step((cmd,HALT))
            obs = w.observation(0)
            t = obs.time
            x,y = car.body.position
            fresh = obs.localization_health=="fresh"
            inside = max(abs(x-1500),abs(y-1000)) <= 300
            if inside:
                center += 1
                confirmed += int(fresh)
            angle_error = abs(math.degrees(math.remainder(obs.navigation_pose[2]-car.body.angle, math.tau)))
            if fresh and inside:
                max_mm = max(max_mm,math.dist(obs.navigation_pose[:2],(x,y)))
                max_deg = max(max_deg,angle_error)
            if suite.delivery_tick == w.elapsed and w.wall_fixes[0].pose:
                fix = w.wall_fixes[0].pose
                wrong += int(abs(math.remainder(fix[2]-w.scan_poses[0][2],math.tau)) > math.pi/2)
            clipped += int(any(suite.imu_sample.gyro_saturated)) if suite.imu_sample else 0
            still += int(inside and suite.recovery.stationary)
            left,right = w.measured_speed[0]
            max_slip = max(max_slip,abs(math.degrees((right-left)/car.c["track"]-obs.gyro_rad_s)))
            if case.startswith("stop") and j==2:
                pause_x = round(x,1)
            if case not in ("cold","slow") and t >= release and fresh and regain is None:
                regain = round(t-release,3)
    return dict(case=case,mode=mode,seed=seed,center_ticks=center,fresh_ticks=confirmed,
                fresh_pct=round(100*confirmed/center,2) if center else None,
                max_mm=round(max_mm,2) if confirmed else None,max_deg=round(max_deg,2) if confirmed else None,
                release_to_fresh_s=regain,wrong_branch=wrong,clipped_ticks=clipped,
                stationary_ticks=still,pause_x=pause_x,max_wheel_gyro_diff_dps=round(max_slip,1))


if __name__ == "__main__":
    rows = [trial(case,mode) for mode in ("Ideal","Nominal","Stress") for case in CASES]
    with (OUT/"v234a_center.csv").open("w",newline="") as f:
        writer = csv.DictWriter(f,rows[0])
        writer.writeheader()
        writer.writerows(rows)
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(2,1,figsize=(9,6),sharex=True,layout="constrained")
    for i,mode in enumerate(("Ideal","Nominal","Stress")):
        group = [r for r in rows if r["mode"]==mode]
        axes[0].bar([j+(i-1)*.24 for j in range(len(CASES))],[r["fresh_pct"] for r in group],.24,label=mode)
        axes[1].plot(range(len(CASES)),[r["max_deg"] for r in group],"o-",label=mode)
    axes[0].set_ylabel("Center fresh time (%)")
    axes[1].set_ylabel("Max fresh yaw error (deg)")
    axes[1].set_xticks(range(len(CASES)),CASES)
    axes[0].legend()
    fig.savefig(OUT/"v234a_center.png",dpi=150)
    from v234_search import trial as search_trial
    search_rows = [search_trial(seed,CENTER_REFERENCE)[0] for seed in range(30)]
    with (OUT/"v234a_search.csv").open("w",newline="") as f:
        writer = csv.DictWriter(f,search_rows[0])
        writer.writeheader()
        writer.writerows(search_rows)
