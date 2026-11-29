"""Compare a recorded trajectory with the current localizer using identical drive inputs."""
import argparse
import json
import math
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sil_core import Simulation


def compare(recording):
    points = []
    wrong = 0
    valid = 0
    transitions = []
    last_status = None
    with recording.open(encoding="utf8") as stream:
        header = json.loads(next(stream))
        options = header["options"]
        options["sensors"]["lidar"]["bridge_center"] = True
        sim = Simulation(options, header["seed"], replay=True)
        world = sim.world
        for line in stream:
            row = json.loads(line)
            if row.get("action") == "drive":
                sim.step(row["input"])
                if world.suites[0].delivery_tick == world.elapsed:
                    fix = world.wall_fixes[0]
                    if fix.status != last_status:
                        transitions.append((world.elapsed/world.c["rate"],fix.status))
                        last_status = fix.status
                    if fix.pose:
                        truth = world.scan_poses[0]
                        valid += 1
                        wrong += int(math.dist(fix.pose[:2],truth[:2]) > 100 or
                                     abs(math.remainder(fix.pose[2]-truth[2],math.tau)) > math.radians(15))
            elif "cars" in row:
                for car,saved in zip(world.cars,row["cars"]):
                    if (*car.body.position,car.body.angle) != tuple(saved["truth"]):
                        raise ValueError(f"Physics mismatch at tick {world.elapsed}")
                c = row["cars"][0]
                yaw = c["truth"][2]
                headings = (c["estimate"][2], c["navigation_pose"][2], world.observation(0).navigation_pose[2])
                points.append((world.elapsed/world.c["rate"], *(math.degrees(math.remainder(h-yaw,math.tau)) for h in headings)))
            elif "end_tick" in row and row["end_tick"] != world.elapsed:
                raise ValueError("Replay length mismatch")
    return points, transitions, valid, wrong


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording",type=Path)
    parser.add_argument("plot",type=Path)
    args = parser.parse_args()
    points, transitions, valid, wrong = compare(args.recording)
    print("samples",len(points),"last",points[-1],"valid",valid,"wrong",wrong)
    print(transitions)
    import matplotlib.pyplot as plt
    fig,ax = plt.subplots(figsize=(9,3.6),layout="constrained")
    t,odom,old,new = zip(*points)
    for data,label,color in ((odom,"Raw odometry","#999999"),(old,"Recorded Nav","#b45a25"),(new,"Updated Nav","#147c72")):
        ax.plot(t,data,label=label,c=color,lw=1.25)
    ax.legend(frameon=False)
    ax.set(xlabel="Simulation time (s)",ylabel="Signed heading error (degrees)")
    ax.grid(alpha=.2)
    fig.savefig(args.plot,dpi=145)
