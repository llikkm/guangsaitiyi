"""Reproduce the V2.3.2 motion benchmark from the repository root."""
import argparse
import csv
from dataclasses import dataclass
import json
import math
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from sil_core import MOTION_REFERENCE, Simulation, settings


@dataclass(frozen=True)
class Case:
    name: str
    actions: tuple
    # Expected endpoint in the starting body frame: forward mm, left mm, cumulative yaw deg.
    target: tuple = (None, None, None)
    start: tuple = (950., 700., 0.)
    mass: float = 1.2
    fault: str = ""


def distance(mm, speed=240.):
    return dict(kind="distance", distance=mm, speed=speed)


def rotation(deg):
    return dict(kind="rotate_by", angle=deg)


def cases():
    yield Case("forward", (distance(500),), (500.,0.,0.))
    yield Case("reverse", (distance(-500),), (-500.,0.,0.))
    for angle in (90,-90,180,-180,360,-360,720,-720):
        yield Case(f"turn_{angle:+}", (rotation(angle),), (0.,0.,angle))
    yield Case("turn_fast_200", (dict(kind="rotate_by",angle=360,turn_speed=200),), (0.,0.,360.))
    yield Case("angular_rate", (dict(kind="velocity",speed=0,omega=100,duration=2.),), (0.,0.,None))
    yield Case("absolute", (dict(kind="rotate_to",angle=90.,turn_speed=90.),), (0.,0.,60.), start=(950.,700.,30.))
    yield Case("absolute_wrap", (dict(kind="rotate_to",angle=-170.,turn_speed=90.),),
               (0.,0.,20.), start=(950.,700.,170.))
    yield Case("arc", (dict(kind="arc",radius=250.,angle=90.,speed=200.),), (250.,250.,90.))
    yield Case("square", tuple([distance(350), rotation(90)]*4), (0.,0.,360.))
    yield Case("velocity", (dict(kind="velocity",speed=200.,omega=0.,duration=1.5),dict(kind="stop")),
               (None,0.,0.))
    yield Case("heading", (dict(kind="heading",speed=200.,angle=0.,duration=1.5),dict(kind="stop")),
               (None,None,-8.), start=(950.,700.,8.))
    for mass, speed in ((.65,240.),(2.30,240.),(1.2,100.),(1.2,450.)):
        yield Case(f"mass_{mass:g}_speed_{speed:g}", (distance(500,speed),), (500.,0.,0.), mass=mass)
    yield Case("localization_loss", (distance(1200),), (1200.,0.,0.), fault="lidar")
    yield Case("wall_spin", (distance(600),), (600.,0.,0.), start=(2730.,700.,0.), fault="wall")
    yield Case("emergency_stop", (distance(1200),), fault="estop")


def point_segment(p, a, b):
    dx,dy = b[0]-a[0], b[1]-a[1]
    u = max(0.,min(1.,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/(dx*dx+dy*dy)))
    return math.dist(p, (a[0]+u*dx, a[1]+u*dy))


def run(case, mode, seed, paths=None):
    o = settings(MOTION_REFERENCE)
    x,y,deg = case.start
    h = math.radians(deg)
    o["scene"] = dict(poses=[(x,y,h),(2660.,1700.,math.pi)], pieces=[])
    for team in o["teams"]:
        team["controller"] = str(HERE.parent / "controllers" / "idle.py")
    o["teams"][0]["vehicle"] = {"mass": case.mass}
    o["sensors"]["mode"] = mode
    sim = Simulation(o,seed)
    w = sim.world
    rate = w.c["rate"]
    for _ in range(round(.25*rate)):
        sim.step()
    sim.start_motion(0,list(case.actions))
    car = w.cars[0]
    b = car.body
    x,y = b.position
    h = b.angle
    co,si = math.cos(h),math.sin(h)
    trace = []
    terminal = zero_output = None
    no_fix, peak_slip = set(),0.
    for tick in range(round(45*rate)):
        before = tick/rate
        if tick == round(.70*rate):
            if case.fault == "estop":
                sim.trip(0)
            elif case.fault == "lidar":
                sensor = w.suites[0].lidar
                sensor.blind.update(range(len(sensor.angles)))
        sim.step()
        t = (tick+1)/rate
        dx,dy = b.position.x-x, b.position.y-y
        # Chipmunk body.angle is continuous through every revolution.
        trace.append((t,dx*co+dy*si,-dx*si+dy*co,math.degrees(b.angle-h),
                      b.velocity.length, math.degrees(b.angular_velocity)))
        no_fix.add(w.observation(0).localization_health)
        peak_slip = max(peak_slip,*(abs(wheel.slip)*1000 for wheel in car.wheels))
        if case.fault == "estop" and before >= .70 and zero_output is None and not any(sim.pwm[0]):
            zero_output = before-.70
        status = sim.motion_status(0)
        if terminal is None and status["state"] in ("completed","failed","cancelled"):
            terminal = t
        if terminal is not None and t >= terminal+.5:
            break
    if paths is not None and mode == "Ideal" and case.name in ("forward","reverse","arc","square","turn_+720","turn_fast_200"):
        paths[case.name] = trace
    _,fx,fy,yaw,v,omega = trace[-1]
    tx,ty,th = case.target
    kind = case.actions[0]["kind"]
    error = math.dist((fx,fy),(tx,ty)) if tx is not None and ty is not None else None
    yaw_err = yaw-th if th is not None else None
    overshoot = lateral = radius_error = square_track = None
    corner_gap = None
    if kind == "distance":
        overshoot = max(0., max(math.copysign(1.,tx)*r[1] for r in trace)-abs(tx)) if tx is not None else None
        lateral = max(abs(r[2]) for r in trace)
    if kind in ("rotate_by","rotate_to"):
        turn_over = max(0.,max(math.copysign(1.,th)*r[3] for r in trace)-abs(th))
    else:
        turn_over = None
    if case.name == "arc":
        radius_error=max(abs(math.hypot(r[1],r[2]-250.)-250.) for r in trace)
    if case.name == "square":
        corners = [(0.,0.),(350.,0.),(350.,350.),(0.,350.),(0.,0.)]
        square_track = max(min(point_segment(r[1:3],a,b) for a,b in zip(corners,corners[1:])) for r in trace)
        corner_gap = max(min(math.dist(c,r[1:3]) for r in trace) for c in corners)
        lateral = overshoot = None
    speed_samples = [r[4] for r in trace if .8 <= r[0] <= 1.3]
    terminal_status = status["state"] if terminal else "bench_timeout"
    return dict(case=case.name, mode=mode, seed=seed, mass_kg=case.mass,
                actions=json.dumps(case.actions,separators=(",",":")),state=terminal_status,
                reason=status.get("reason"),terminal_s=terminal,forward_mm=fx,left_mm=fy,
                yaw_unwrapped_deg=yaw,target_forward_mm=tx,target_left_mm=ty,target_yaw_deg=th,
                end_xy_error_mm=error,yaw_error_deg=yaw_err,linear_overshoot_mm=overshoot,
                angular_overshoot_deg=turn_over,max_cross_track_mm=lateral,arc_max_radius_error_mm=radius_error,
                square_max_track_error_mm=square_track,square_max_corner_gap_mm=corner_gap,
                interval_speed_mm_s=sum(speed_samples)/len(speed_samples) if speed_samples else None,
                interval_omega_deg_s=sum(r[5] for r in trace if .8 <= r[0] <= 1.3)/len(speed_samples) if speed_samples else None,
                peak_body_speed_mm_s=max(r[4] for r in trace),peak_omega_deg_s=max(abs(r[5]) for r in trace),
                peak_wheel_slip_mm_s=peak_slip,stop_body_speed_mm_s=v,stop_omega_deg_s=omega,
                estop_zero_pwm_delay_s=zero_output,localization_states="|".join(sorted(no_fix)))


def plot_paths(paths, output):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(2, 3, figsize=(12, 6.6), constrained_layout=True)
    for ax,(name,trace) in zip(axes.flat,paths.items()):
        t,x,y,h,_,_ = zip(*trace)
        if name.startswith("turn_"):
            goal = 720 if name == "turn_+720" else 360
            ax.axhline(goal,color="0.6",ls="--")
            ax.plot(t,h)
            ax.set(xlabel="Time (s)",ylabel="Accumulated yaw (deg)")
        else:
            if name=="arc":
                circle=[math.radians(i) for i in range(91)]
                ax.plot([250*math.sin(a) for a in circle],[250*(1-math.cos(a)) for a in circle],"--",color="0.6")
            if name=="square":
                ax.plot([0,350,350,0,0],[0,0,350,350,0],"--",color="0.6")
            if name in ("forward","reverse"):
                ax.scatter([500 if name=="forward" else -500],[0],marker="x",color="black",label="Target")
            ax.plot(x,y)
            ax.scatter([x[-1]],[y[-1]],s=16,color="tab:red",label="End")
            ax.set(xlabel="Forward (mm)",ylabel="Left (mm)",aspect="equal")
            ax.legend(fontsize=8)
        ax.set_title(name.replace("_"," "))
        ax.grid(alpha=.22)
    fig.savefig(output,dpi=140)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,default=HERE/"motion_bench.csv")
    parser.add_argument("--case",action="append",choices=[c.name for c in cases()])
    parser.add_argument("--mode",action="append",choices=["Ideal","Nominal","Stress"])
    parser.add_argument("--plot",type=Path,help="Plot all six reference Ideal trajectories")
    args = parser.parse_args()
    paths = {}
    rows = []
    for case in cases():
        if args.case and case.name not in args.case:
            continue
        for mode in args.mode or ("Ideal","Nominal","Stress"):
            row = run(case,mode,42,paths if args.plot else None)
            rows.append(row)
            print(case.name,mode,row["state"],row["reason"],flush=True)
    with args.output.open("w",newline="",encoding="utf-8") as out:
        writer = csv.DictWriter(out,rows[0])
        writer.writeheader()
        writer.writerows(rows)
    if args.plot:
        if len(paths)!=6: parser.error("--plot needs the six standard Ideal trajectories")
        plot_paths(paths,args.plot)


if __name__ == "__main__":
    main()
