"""Independent, truth-based transport evaluation. Run from any directory."""
import argparse
import csv
import math
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import pymunk as pm
from sil_core import PUSH_REFERENCE, Simulation, configure_push_test, settings

OUT=Path(__file__).with_name("v235_results")
SPECIAL=("outside_fov","behind","detour","center","near_wall","slip","dropout","occlusion",
         "localization","blocked","estop","blind_zone","team_b")


def trial(params):
    mode,case,seed=params
    o=settings(PUSH_REFERENCE)
    o["sensors"]["mode"]=mode
    team=int(case=="team_b")
    cam=o["teams"][team]["camera"]
    cam.update(enabled=True, noise_mm={"Ideal":0,"Nominal":2,"Stress":5}[mode],
               miss_probability={"Ideal":0,"Nominal":.03,"Stress":.12}[mode])
    if case!="random":
        start=[850,850,0.]
        p=[1500,1100]
        if case=="outside_fov": start[2]=-math.pi/2
        if case=="behind": start=[900,1050,math.pi]
        if case=="center": p=[1500,1000]
        if case=="near_wall": start,p=[900,550,-.4],[1450,135]
        if case=="blocked": start,p=[2300,1100,0],[2925,1110]
        if case=="blind_zone": cam["near_mm"]=200
        o["scene"]=dict(poses=[start,[2700,1750,math.pi]],pieces=[[team,6,*p]])
        if team: o["scene"]["poses"]=[[240,280,0],[2250,1200,math.pi]]
    configure_push_test(o,team,seed)
    s=Simulation(o,seed)
    w=s.world
    car=w.cars[team]
    body=w.pieces[0][2]
    job=s.motions[team]
    path=[(0.,*car.body.position,*body.position,job.phase)]
    first=None
    distance=0.
    collisions=0
    previous=set()
    slipped=0
    held=False
    start_fault=None
    blocker=None
    original_blind=w.suites[team].lidar.blind.copy()
    miss=cam["miss_probability"]
    while job.state=="running" and w.elapsed < w.c["rate"]*105:
        t=w.elapsed/w.c["rate"]
        phase=job.phase
        if start_fault is None and phase=="PUSH" and (case!="slip" or held):
            start_fault=t
            if case=="estop": s.trip(team)
            if case=="slip":
                body.apply_impulse_at_world_point(car.body.rotation_vector.perpendicular()*body.mass*590,body.position)
        span=t-start_fault if start_fault is not None else -1
        if case=="dropout": w.cameras[team].c["miss_probability"]=1 if 0<=span<.48 else miss
        if case=="localization":
            w.suites[team].lidar.blind=set(range(len(w.suites[team].lidar.angles))) if 0<=span<1.2 else original_blind
        if case=="occlusion" and 0<=span<.5:
            if blocker is None:
                blocker=pm.Circle(pm.Body(body_type=pm.Body.KINEMATIC),30)
                blocker.sensor=True
                w.space.add(blocker.body,blocker)
                w.heights[blocker]=10
            blocker.body.position=car.body.local_to_world((60,0))
            w.space.reindex_shapes_for_body(blocker.body)
        elif blocker is not None:
            w.space.remove(blocker,blocker.body)
            del w.heights[blocker]
            blocker=None
        before=car.body.position
        s.step()
        distance+=before.get_distance(car.body.position)
        touched=set()
        for shape in (car.shape,*car.rails):
            for hit in w.space.shape_query(shape):
                if hit.shape.sensor or hit.shape.body==car.body: continue
                touched.add(hit.shape.body)
        if body in touched: held=True
        if held and body not in touched and abs(car.body.world_to_local(body.position).y)>job.half_width+job.radius:
            held=False
            slipped+=1
        new_contacts=touched-previous
        if phase=="PUSH":
            new_contacts.discard(body)
        collisions+=len(new_contacts)
        previous=touched
        if first is None and w.match.scores[team]>0: first=w.elapsed/w.c["rate"]
        if w.elapsed%40==0:
            path.append((w.elapsed/w.c["rate"],*car.body.position,*body.position,job.phase))
    path.append((w.elapsed/w.c["rate"],*car.body.position,*body.position,job.phase))
    terminal_score = w.match.scores[team]>0
    # Judge after a further half second of stopping to include inertial motion.
    for _ in range(round(.5*w.c["rate"])):
        s.step()
        if first is None and w.match.scores[team]>0: first=w.elapsed/w.c["rate"]
    scored=w.match.scores[team]>0
    completed=job.state=="completed"
    row=dict(mode=mode,case=case,seed=seed,team=team,x=o["scene"]["pieces"][0][2],
             y=o["scene"]["pieces"][0][3],completed=completed,scored=scored,
             first_score_s=first,elapsed_s=round(job.now-job.started,3),travel_mm=round(distance,1),
             slips=slipped,detected_slips=job.slips,attempts=job.retries,recaptured=job.recaptured,
             collisions=collisions,terminal_score=terminal_score,
             false_score=int(completed and not (terminal_score and scored)),phase=job.failure_phase,
             reason=job.reason,injection_s=start_fault if case in ("slip","dropout","occlusion","localization","estop") else None)
    return row,path


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--quick",action="store_true")
    args=parser.parse_args()
    specs=[(m,"random",i) for m in ("Ideal","Nominal","Stress") for i in range(30)]
    specs += [(m,c,42) for m in ("Ideal","Nominal","Stress") for c in SPECIAL]
    if args.quick:
        for spec in (specs[0],specs[1],("Ideal","center",42)):
            print(trial(spec)[0],flush=True)
        sys.exit()
    OUT.mkdir(exist_ok=True)
    with ProcessPoolExecutor(max_workers=4) as pool:
        results=list(pool.map(trial,specs))
    rows=[r for r,_ in results]
    with (OUT/"trials.csv").open("w",newline="") as f:
        writer=csv.DictWriter(f,rows[0])
        writer.writeheader()
        writer.writerows(rows)
    with (OUT/"trajectories.csv").open("w",newline="") as f:
        writer=csv.writer(f)
        writer.writerow(["mode","case","seed","time_s","car_x","car_y","piece_x","piece_y","phase"])
        for r,path in results:
            writer.writerows((r["mode"],r["case"],r["seed"],*pt) for pt in path)
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    fig,axes=plt.subplots(2,2,figsize=(10,6.5),layout="constrained")
    for ax,case in zip(axes.flat,("random","detour","slip","blocked")):
        r,path=next((r,p) for r,p in results if r["mode"]=="Ideal" and r["case"]==case)
        ax.add_patch(Rectangle((0,700),400,600,facecolor="#d2eada"))
        ax.plot([p[1] for p in path],[p[2] for p in path],label="Car")
        ax.plot([p[3] for p in path],[p[4] for p in path],label="Piece")
        ax.scatter(*path[0][1:3],s=25,marker="o",c="tab:blue")
        ax.scatter(*path[-1][3:5],s=38,marker="x",c="tab:orange")
        ax.set(xlim=(0,3000),ylim=(0,2000),aspect="equal",title=case+" | "+r["reason"])
    axes.flat[0].legend()
    fig.savefig(OUT/"paths.png",dpi=150)
