"""Direct closed-loop wheel-speed trials for the unmodified push physics."""
import csv
import math
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from robot_api import WheelSpeed, MotorCommand
from sil_core import Simulation, CENTER_REFERENCE, settings

OUT = Path(__file__).with_name("v235_results")


def trial(offset, speed, friction, bumper, release):
    o = settings(CENTER_REFERENCE)
    o["scene"] = dict(poses=[[950,1000,math.pi],[2750,1700,0]],pieces=[[0,6,720,1000+offset]])
    o["teams"][0]["vehicle"] = dict(bumper=bumper)
    o["config"]["piece_mu"] = friction
    s = Simulation(o)
    w = s.world
    piece, car = w.pieces[0][2], w.cars[0]
    elapsed = 0
    first_score = None
    slipped = 0
    contacted = False
    held = False
    last_contact_x = parked_x = None
    drive_s = 530/speed
    stop_x = None
    while elapsed < drive_s + 1.5:
        if elapsed < drive_s:
            cmd = WheelSpeed(speed,speed)
        else:
            if stop_x is None:
                stop_x = piece.position.x
            cmd = WheelSpeed(-100,-100) if release and elapsed < drive_s+.6 else MotorCommand(0,0)
        s.manual[0] = cmd
        s.step()
        elapsed = w.elapsed/w.c["rate"]
        hit = any(h.shape.body == piece for shape in (car.shape,*car.rails) for h in w.space.shape_query(shape))
        if hit:
            held = True
            last_contact_x = piece.position.x
        if held and not hit and elapsed < drive_s and abs(car.body.world_to_local(piece.position).y)>car.c["breadth"]/2:
            slipped += 1
            held=False
        if (parked_x is None and elapsed>drive_s+(.6 if release else 0)
                and car.body.velocity.length<1):
            parked_x=piece.position.x
        contacted = hit
        if first_score is None and w.match.scores[0]>0:
            first_score = elapsed
    return dict(offset=offset,speed=speed,mu=friction,bumper=bumper,reverse_release=release,
                distance_mm=720-piece.position.x,lateral_mm=piece.position.y-1000-offset,
                after_drive_mm=stop_x-piece.position.x,
                after_detach_mm=last_contact_x-piece.position.x if last_contact_x is not None and not contacted else None,
                after_car_parked_mm=parked_x-piece.position.x if parked_x is not None else None,
                slip_events=slipped,scored=w.match.scores[0]>0,
                first_score_s=first_score,drive_s=drive_s)


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    cases = [(d,150,.105,b,False) for b in ("flat","u","custom") for d in (0,45,95,125)]
    cases += [(0,v,f,"flat",r) for v in (80,240) for f in (.04,.22) for r in (False,True)]
    rows = [trial(*case) for case in cases]
    with (OUT/"contact.csv").open("w",newline="") as f:
        wr=csv.DictWriter(f,rows[0])
        wr.writeheader()
        wr.writerows(rows)
    for row in rows:
        print(row["bumper"],row["offset"],round(row["distance_mm"]),row["scored"])
