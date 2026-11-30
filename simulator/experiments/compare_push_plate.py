"""Compare the selected piece approach against the original manual recording."""
import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sil import inputs
from sil_core import Simulation, load_controller


def compare(recording, plot):
    import matplotlib.pyplot as plt
    with recording.open(encoding="utf8") as stream:
        meta = json.loads(next(stream))
        sim = Simulation(meta["options"], meta["seed"], replay=True)
        for row in inputs(stream):
            if row["time_s"] >= 63.85:
                break
            sim.step(row)
    w = sim.world
    w.c["camera_ignores_push_plates"] = True
    sim.replay = False
    for i, team in enumerate(sim.options["teams"]):
        controller, _ = load_controller(team, i)
        controller.reset(team.get("options", {}))
        sim.controllers.append(controller)
    sim.start_search(0)
    updated = [tuple(w.cars[0].body.position)]
    while sim.motions[0].state == "running":
        sim.step()
        updated.append(tuple(w.cars[0].body.position))
    goal = sim.motion_status(0)["search_goal"]
    end = w.elapsed/w.c["rate"]
    original = []
    with recording.open(encoding="utf8") as stream:
        next(stream)
        for line in stream:
            row = json.loads(line)
            if "cars" in row and 63.85 <= row["tick"]/w.c["rate"] <= 65.42:
                original.append(row["cars"][0]["truth"][:2])
    fig, ax = plt.subplots(figsize=(6,5))
    ax.plot(*zip(*updated),label="Corrected approach",color="teal")
    ax.plot(*zip(*original),"--",label="Original attempt",color="darkorange")
    ax.scatter(*goal,marker="*",s=140,color="goldenrod",label="Commanded stop")
    ax.scatter(*updated[-1],color="teal",label=f"Final position ({end:.2f} s)")
    ax.scatter(*original[-1],color="darkorange")
    ax.set(aspect="equal",xlabel="Map X (mm)",ylabel="Map Y (mm)",title="Approach to piece #131")
    ax.legend()
    fig.tight_layout()
    fig.savefig(plot)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording",type=Path)
    parser.add_argument("plot",type=Path)
    args = parser.parse_args()
    compare(args.recording,args.plot)
