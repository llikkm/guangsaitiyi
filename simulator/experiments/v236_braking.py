"""Measure forward stopping travel when the simulated camera loses a pushed piece."""
import csv
import math
from pathlib import Path

from v236_bench import OUT, SPEEDS, Simulation, make_options


def measure(speed, delay):
    options = make_options("E","speed",42,speed)
    options["teams"][0]["camera"]["delay_s"] = delay
    sim = Simulation(options,42)
    world = sim.world
    car = world.cars[0].body
    start = began = empty = None
    peak_request = 0.
    for _ in range(12000):
        sim.step()
        job = sim.motions[0].job
        t = world.elapsed/world.c["rate"]
        if job.phase=="PUSH" and job.speed_stage=="push" and began is None:
            began=t
        if start is None and began is not None and t-began>=.85:
            start,axis,position,v0=t,car.rotation_vector,car.position,car.velocity.dot(car.rotation_vector)
            world.cameras[0].c["miss_probability"]=1.
        if start is None:
            continue
        frame = world.cameras[0].frame
        if frame and not frame.pieces and empty is None:
            empty = t
        if empty is not None and job.phase=="PUSH" and t>empty+.01:
            peak_request = max(peak_request,job.drive.v)
        if empty is not None and car.velocity.dot(axis)<5:
            return dict(setting_mm_s=speed,camera_delay_s=delay,initial_actual_mm_s=round(v0,2),
                        empty_delivered_s=round(empty-start,3),braking_s=round(t-start,3),
                        forward_travel_mm=round((car.position-position).dot(axis),2),
                        max_blind_request_mm_s=round(peak_request,3),phase=job.phase)
    raise RuntimeError(f"Missing stop: {speed}, {delay}")


if __name__=="__main__":
    OUT.mkdir(exist_ok=True)
    rows=[measure(speed,delay) for delay in (.035,.10) for speed in SPEEDS]
    if any(row["max_blind_request_mm_s"]>40 for row in rows):
        raise AssertionError("Blind forward command exceeded 40 mm/s")
    with (OUT/"camera_braking.csv").open("w",newline="",encoding="utf-8-sig") as f:
        writer=csv.DictWriter(f,rows[0])
        writer.writeheader()
        writer.writerows(rows)
