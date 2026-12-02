"""Paired 120 s regulation-time experiments. Controllers receive ordinary observations."""
import argparse
import csv
import json
import math
import random
import statistics
import sys
import time
from collections import Counter
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from sil_core import PUSH_REFERENCE, Simulation, settings

OUT = HERE / "v236_results"
CASES = ("solo", "collinear", "parallel", "mixed", "dense", "wall", "dynamic")
SPEEDS = (120, 200, 300, 400, 500)


def scene(case):
    if case in ("full", "dynamic"):
        return {}
    pieces = {
        "solo": [(0, 4, 1500, 1000)],
        "speed": [(0, 4, 1500, 1000)],
        "collinear": [(0, 4, 1500, 1000), (0, 6, 1420, 1000)],
        "parallel": [(0, 4, 1500, 963), (0, 6, 1500, 1037)],
        "mixed": [(0, 4, 1500, 1000), (1, 0, 1420, 1000)],
        "dense": [(i % 2, (4, 0, 2, 6)[i % 4], 1420 + (i % 3) * 80, 920 + (i // 3) * 80)
                  for i in range(9)],
        "wall": [(0, 4, 1450, 135)],
    }
    return {"poses": [[850, 850, 0], [2700, 1750, math.pi]], "pieces": pieces[case]}


def make_options(variant, case, seed, speed):
    opts = settings(PUSH_REFERENCE)
    opts["scene"] = scene(case)
    if case=="speed" and seed!=42:
        rng = random.Random(seed)
        opts["scene"]["pieces"][0] = (0,4,1500+rng.uniform(-200,200),1000+rng.uniform(-200,200))
    if variant == "A":
        opts["push_test"] = 0
    else:
        from push_setup236 import configure
        configure(opts, dict(variant=variant, scenario="custom" if opts["scene"] else "full",
                             push_speed=speed), team=0, seed=seed)
    if case == "dynamic":
        opts["teams"][1]["controller"] = str(HERE / "v236_traffic.py")
    return opts


def inside_goal(p, side, c):
    x, y = p
    r = c["diameter"]/2
    depth = c["width"]-x if side else x
    return r < depth < c["goal_depth"]-r and abs(y-c["height"]/2)+r < c["goal_width"]/2


def trial(spec):
    variant, case, seed, speed = spec
    opts = make_options(*spec)
    sim = Simulation(opts, seed)
    w = sim.world
    car, opp = w.cars
    rate = w.c["rate"]
    pieces = list(w.pieces)
    horizon = round(rate*120)
    stage = Counter()
    phase = old_phase = ""
    score_steps, task_gaps, path = [], [], []
    first = None
    prev_score = 0
    max_score = 0
    previous = car.body.position
    previous_opp = opp.body.position
    angle = car.body.angle
    travel = opp_travel = rotation = spin_rotation = spin_time = stop_time = 0.
    stops = spin_count = 0
    stopped_for = spin_for = moving_for = 0.
    had_motion = False
    minimum_distance = math.inf
    max_simultaneous = physical_slips = 0
    held = set()
    slipped_ids = set()
    multi_push_time = 0.
    opposing_displacement = 0.
    starts = [b.position for _, _, b in pieces]
    goals = set()
    ever = set()
    time_start = time.monotonic()
    count_plans = 0
    task_started = None
    task_durations = []
    forward_speeds, frame_ages = [], []
    brake_from = None
    brake_distances = []
    for tick in range(horizon):
        row = sim.step()
        status = row["motion_status"][0]
        phase = status["phase"]
        stage[phase] += 1
        if phase == "PLAN" and old_phase != phase:
            count_plans += 1
        if phase in ("SELECT","SELECT_TARGET") and phase != old_phase and task_started is None:
            task_started = tick/rate
        previous_phase,old_phase = old_phase,phase
        pos, opp_pos = car.body.position, opp.body.position
        travel += pos.get_distance(previous)
        opp_travel += opp_pos.get_distance(previous_opp)
        delta = abs(math.degrees(car.body.angle-angle))
        rotation += delta
        previous, previous_opp, angle = pos, opp_pos, car.body.angle
        minimum_distance = min(minimum_distance, pos.get_distance(opp_pos))
        velocity = car.body.velocity.length
        if phase=="PUSH":
            forward_speeds.append(car.body.velocity.dot(car.body.rotation_vector))
            frame = w.cameras[0].frame
            if frame:
                frame_ages.append(max(0.,(tick+1)/rate-frame.timestamp))
        if previous_phase=="PUSH" and phase!="PUSH":
            brake_from = pos
        if brake_from is not None and (velocity<5 or phase=="PUSH"):
            brake_distances.append(pos.get_distance(brake_from))
            brake_from = None
        angular = abs(math.degrees(car.body.angular_velocity))
        stationary = velocity < 5 and angular < 5
        active = status["state"] == "running"
        if active and stationary:
            stopped_for += 1/rate
            if had_motion and stopped_for >= .25 and stopped_for-1/rate < .25:
                stops += 1
            stop_time += 1/rate
        else:
            stopped_for = 0.
            if active:
                had_motion = True
        if active and velocity < 25 and angular >= 15:
            spin_for += 1/rate
            spin_time += 1/rate
            spin_rotation += delta
            if spin_for >= .15 and spin_for-1/rate < .15:
                spin_count += 1
        else:
            spin_for = 0.
        # Keep first-round body references across a possible draw/reset on the final tick.
        score = w.match.scores[0] if w.match.round == 0 else prev_score
        if tick % 10 == 0 or score != prev_score or tick == horizon-1:
            now = (tick+1)/rate
            goals = {i for i,(team,_,b) in enumerate(pieces)
                     if team == 0 and inside_goal(b.position, 0, w.c)}
            true_score = sum(w.c["points"][pieces[i][1]] for i in goals)
            if not w.match.round and true_score != score:
                raise AssertionError((true_score, score))
            if goals-ever:
                if first is None:
                    first = now
                if score_steps:
                    task_gaps.append(now-score_steps[-1])
                score_steps.append(now)
            ever |= goals
            max_score = max(max_score, true_score)
            if tick % 10 == 0:
                contacted = set()
                for shape in (car.shape, *car.rails):
                    for hit in w.space.shape_query(shape):
                        contacted.add(hit.shape.body)
                front = set()
                for i,(team,_,body) in enumerate(pieces):
                    if team != 0:
                        continue
                    local = car.body.world_to_local(body.position)
                    if body in contacted and local.x > 35 and phase in ("PUSH","PUSH_GROUP","PUSH_SINGLE"):
                        held.add(i)
                        slipped_ids.discard(i)
                        front.add(i)
                    elif i in held and body not in contacted and abs(local.y)>car.c["breadth"]/2+w.c["diameter"]/2:
                        if i not in goals and phase in ("PUSH","PUSH_GROUP","PUSH_SINGLE") and i not in slipped_ids:
                            physical_slips += 1
                            slipped_ids.add(i)
                        held.discard(i)
                if phase not in ("PUSH","PUSH_GROUP","PUSH_SINGLE"):
                    held.clear()
                max_simultaneous = max(max_simultaneous,len(front))
                if len(front) >= 2:
                    multi_push_time += 10/rate
        prev_score = score
        if tick % (rate//2) == 0 or tick == horizon-1:
            path.append([(tick+1)/rate, round(pos.x,1),round(pos.y,1),round(opp_pos.x,1),round(opp_pos.y,1),
                         round(math.degrees(angle),2),phase,score, status.get("reason",""),
                         str(status.get("selected","")),round(velocity,1)])
        if task_started is not None and (phase in ("COMPLETED","FAILED","NEXT_TARGET") and phase != previous_phase
                                         or status["state"] != "running"):
            task_durations.append((tick+1)/rate-task_started)
            task_started = None
    score_at_120 = sum(w.c["points"][pieces[i][1]] for i in goals)
    while not w.match.result and not w.match.round:
        sim.step()
        if w.elapsed-horizon>10*rate:
            raise RuntimeError("Regulation settling exceeded ten seconds")
    goals = {i for i,(team,_,b) in enumerate(pieces) if team==0 and inside_goal(b.position,0,w.c)}
    if goals and first is None:
        first = w.elapsed/rate
    ever |= goals
    endings = []
    start = None
    for event in status.get("events",[]):
        if event["event"]=="selected":
            start = event["time"]
        elif event["event"] in ("confirmed","failed","switched") and start is not None:
            endings.append((event["reason"],event["time"]-start))
            start = None
    if endings:
        task_durations = [duration for _,duration in endings]
    opposing_displacement = sum(b.position.get_distance(starts[i]) for i,(team,_,b) in enumerate(pieces) if team)
    own_into_other = sum(inside_goal(b.position,1,w.c) for team,_,b in pieces if team == 0)
    opp_in_own = sum(inside_goal(b.position,0,w.c) for team,_,b in pieces if team == 1)
    truth_score = sum(w.c["points"][pieces[i][1]] for i in goals)
    result = dict(variant=variant, case=case, seed=seed, speed=speed, elapsed_s=horizon/rate, pieces=len(pieces),
                  score=truth_score,score_at_120=score_at_120,settled_s=w.elapsed/rate,
                  scored_pieces=len(goals), ever_scored=len(ever), peak_score=max(max_score,truth_score),
                  first_score_s=first, score_intervals_s=task_gaps, task_durations_s=task_durations,
                  task_end_reasons=[reason for reason,_ in endings] or [status.get("reason") or "regulation_end"],
                  mean_push_mm_s=statistics.fmean(forward_speeds) if forward_speeds else 0,
                  peak_push_mm_s=max(forward_speeds,default=0),max_frame_age_s=max(frame_ages,default=0),
                  max_stop_distance_mm=max(brake_distances,default=0),
                  travel_mm=travel, rotation_deg=rotation, stops=stops, stopped_active_s=stop_time,
                  spin_count=spin_count, spin_s=spin_time, spin_deg=spin_rotation, physical_slips=physical_slips,
                  max_contacted_own=max_simultaneous, multi_contact_s=multi_push_time, other_goal_own=own_into_other,
                  own_goal_other=opp_in_own, opponent_piece_displacement_mm=opposing_displacement,
                  opponent_travel_mm=opp_travel, closest_opponent_mm=minimum_distance,
                  retries=status.get("retries",0), recaptures=status.get("recaptured",0),
                  detected_slips=status.get("slips",0), replans=max(0,count_plans-1),
                  last_state=status["state"], last_phase=phase,last_reason=status.get("reason",""),
                  phase_seconds={k:v/rate for k,v in stage.items()}, walltime_s=time.monotonic()-time_start)
    for k,v in status.items():
        if isinstance(v,(int,float,str)) and k not in result and k not in ("selected","target_v","target_omega"):
            result["controller_"+k]=v
    return {k:round(v,4) if isinstance(v,float) else v for k,v in result.items()},path


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--variants",default="ABCDE")
    parser.add_argument("--cases",default="full,"+",".join(CASES)+",speed")
    parser.add_argument("--seeds",type=int,default=20)
    parser.add_argument("--first-seed",type=int,default=45)
    parser.add_argument("--workers",type=int,default=10)
    parser.add_argument("--cache",type=Path,required=True)
    parser.add_argument("--force", action="store_true")
    args = parser.parse_args()
    args.cache.mkdir(parents=True,exist_ok=True)
    specs = [(v,case,seed,speed) for case in args.cases.split(",") for seed in
             (range(args.first_seed,args.first_seed+args.seeds) if case=="full" else
              range(42,47) if case=="speed" else [42]) for v in args.variants
             for speed in (SPEEDS if case=="speed" else [300 if v in ("C","E") else 120]) if case!="speed" or v=="E"]
    def destination(spec):
        return args.cache/("_".join(map(str,spec))+".json")
    specs = [s for s in specs if args.force or not destination(s).exists()]
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        futures={pool.submit(trial,s):s for s in specs}
        for done in as_completed(futures):
            spec=futures[done]
            row,path=done.result()
            destination(spec).write_text(json.dumps([row,path],allow_nan=False),encoding="utf8")
            print(spec,row["score"],row["last_reason"],round(row["walltime_s"],1),flush=True)


if __name__=="__main__":
    main()
