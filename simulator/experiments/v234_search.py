"""Seeded closed-loop evaluation. Physics truth is read only by the evaluator."""
import csv
import math
from pathlib import Path
import random
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sil_core import Simulation, VISION_REFERENCE, settings

OUT = Path(__file__).with_name("v234_results")


def trial(seed, profile=VISION_REFERENCE):
    rng = random.Random(seed)
    o = settings(profile)
    x, y = rng.uniform(1200,1800), rng.uniform(700,1300)
    o["scene"] = dict(pieces=[[0,rng.randrange(7),x,y]])
    sim = Simulation(o, seed)
    sim.start_search(0)
    w = sim.world
    contact = False
    collisions = 0
    path = []
    while sim.motions[0].state == "running":
        sim.step()
        car, piece = w.cars[0], w.pieces[0][2]
        hit = any(info.shape.body == piece for shape in (car.shape,*car.rails)
                  for info in w.space.shape_query(shape))
        collisions += int(hit and not contact)
        contact = hit
        if w.elapsed % 40 == 0:
            path.append(tuple(car.body.position))
    job = sim.motions[0]
    return dict(seed=seed,x=x,y=y,discovery_s=job.discovery,end_s=w.elapsed/w.c["rate"],
                state=job.state,reason=job.reason,
                standoff_error_mm=abs(car.body.position.get_distance(piece.position)-job.clearance),
                collisions=collisions), path


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    rows, trails = [], []
    for seed in range(30):
        row, path = trial(seed)
        rows.append(row)
        trails.extend((seed,*pt) for pt in path)
        print(seed, row["state"], row["reason"], flush=True)
    with (OUT/"trials.csv").open("w",newline="") as f:
        w = csv.DictWriter(f, fieldnames=rows[0])
        w.writeheader()
        w.writerows(rows)
    with (OUT/"trajectories.csv").open("w",newline="") as f:
        w = csv.writer(f)
        w.writerow(["seed","x_mm","y_mm"])
        w.writerows(trails)
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    from matplotlib.patches import Rectangle
    fig, ax = plt.subplots(figsize=(9,5.5))
    ax.add_patch(Rectangle((1200,700),600,600,fill=False,ls="--",ec="0.5"))
    for row in rows:
        points = [(x,y) for seed,x,y in trails if seed == row["seed"]]
        color = "#19745e" if row["state"] == "completed" else "#ad4929"
        ax.plot(*zip(*points),color=color,alpha=.55,lw=1)
        ax.scatter(row["x"],row["y"],s=18,color=color,marker="x")
        ax.scatter(*points[-1],s=9,color=color)
    ax.legend(handles=[Line2D([],[],color="#19745e",label="Confirmed"),
                       Line2D([],[],color="#ad4929",label="Stopped without confirmation"),
                       Line2D([],[],marker="x",color="0.35",ls="",label="Piece (truth)")])
    ax.set(aspect="equal",xlabel="Map X (mm)",ylabel="Map Y (mm)",title="Single-piece search | 30 seeded trials")
    fig.tight_layout()
    fig.savefig(OUT/"paths.png",dpi=150)
