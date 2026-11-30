"""Compare localization on a recorded drive with identical motor and sensor inputs."""
import argparse
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sil_core import Simulation


def compare(path, center_history=False):
    with path.open(encoding="utf8") as stream:
        meta = json.loads(next(stream))
        options = meta["options"]
        options["sensors"]["lidar"]["scan_continuity"] = True
        if center_history:
            options["sensors"]["lidar"]["center_history"] = True
        sim = Simulation(options, meta["seed"], replay=True)
        old_count = new_count = total = 0
        worst_error = worst_angle = 0.
        recoveries = []
        previous = 0
        samples = []
        for line in stream:
            row = json.loads(line)
            if "input" in row:
                sim.step(row["input"])
            if "cars" not in row:
                continue
            obs = sim.world.observation(0)
            car = row["cars"][0]
            truth = car["truth"]
            if math.dist(sim.world.cars[0].body.position, truth[:2]) > .01:
                raise ValueError("Recorded drive diverged")
            old_count += car["localization_health"] == "fresh"
            fresh = obs.localization_health == "fresh"
            new_count += fresh
            total += 1
            err = math.dist(obs.navigation_pose[:2], truth[:2])
            angle = abs(math.degrees(math.remainder(obs.navigation_pose[2]-truth[2], math.tau)))
            if fresh:
                worst_error = max(worst_error, err)
                worst_angle = max(worst_angle, angle)
            if obs.recovery_status["count"] > previous:
                recoveries.append(round(obs.time,2))
                previous = obs.recovery_status["count"]
            samples.append((obs.time, math.dist(car["navigation_pose"][:2],truth[:2]), err,
                            car["localization_health"] == "fresh", fresh))
    print(path.parent.name, "fresh old/new/total",old_count,new_count,total,
          "recovered",recoveries,"worst fresh mm/deg",round(worst_error,2),round(worst_angle,2),
          "last old/new mm",samples[-1][1:3],flush=True)
    return samples


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording",type=Path)
    parser.add_argument("--plot",type=Path)
    parser.add_argument("--center-history", action="store_true")
    args = parser.parse_args()
    rows = compare(args.recording,args.center_history)
    if args.plot:
        import matplotlib.pyplot as plt
        times,old,new,a,b = zip(*rows)
        fig,(top,bottom) = plt.subplots(2,1,sharex=True,figsize=(8,5))
        top.plot(times,old,label="Recorded Nav")
        top.plot(times,new,label="Updated Nav")
        top.set_ylabel("Position error (mm)")
        top.legend()
        bottom.step(times,a,label="Recorded",where="post")
        bottom.step(times,b,label="Updated",where="post",linestyle="--")
        bottom.set(yticks=[0,1],yticklabels=["Unconfirmed","Fresh"],xlabel="Simulation time (s)")
        bottom.legend()
        fig.tight_layout()
        fig.savefig(args.plot)
