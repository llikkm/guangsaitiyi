"""Two-dimensional camera visibility. Only the sensor sees physics objects."""
from collections import deque
import math
import random

import pymunk as pm
from piece_map import CameraFrame, PieceObservation

DEFAULTS = dict(enabled=True, fov_deg=90., far_mm=1500., near_mm=100., forward_mm=0.,
                lateral_mm=0., yaw_deg=0., hz=20., delay_s=.05, noise_mm=0.,
                miss_probability=0., wrong_kind_probability=0.)


class Camera:
    def __init__(self, options, seed, rate):
        c = DEFAULTS | options
        if (set(c) != set(DEFAULTS) or type(c["enabled"]) is not bool
                or not all(type(v) in (int, float) and math.isfinite(v)
                           for k, v in c.items() if k != "enabled")
                or not 0 < c["fov_deg"] <= 360 or not 0 <= c["near_mm"] < c["far_mm"]
                or not 0 < c["hz"] <= rate or min(c["delay_s"], c["noise_mm"]) < 0
                or not all(0 <= c[k] <= 1 for k in ("miss_probability", "wrong_kind_probability"))):
            raise ValueError("Invalid camera configuration")
        self.c = c
        self.rng = random.Random(seed)
        self.pending = deque()
        self.next_time = None
        self.frame = self.delivery_tick = None

    def mount_pose(self, car):
        c = self.c
        origin = car.body.local_to_world((c["forward_mm"], c["lateral_mm"]))
        axis = car.body.angle + math.radians(c["yaw_deg"])
        return origin, axis

    def capture(self, world, index, now):
        c = self.c
        car = world.cars[index]
        origin, axis = self.mount_pose(car)
        transparent = {car.shape}
        if world.c.get("camera_ignores_other_pieces", True):
            for _, _, piece_body in world.pieces:
                transparent.update(piece_body.shapes)
        if world.c.get("camera_ignores_push_plates", True):
            for vehicle in world.cars:
                transparent.update(vehicle.rails)
        pieces = []
        for team, kind, body in world.pieces:
            offset = body.position - origin
            bearing = offset.angle - axis
            if (not c["near_mm"] <= offset.length <= c["far_mm"]
                    or abs(math.atan2(math.sin(bearing), math.cos(bearing))) >
                    math.radians(c["fov_deg"] / 2) + 1e-12):
                continue
            hits = world.space.segment_query(origin, body.position, 0, pm.ShapeFilter())
            if any(hit.shape not in transparent and hit.shape.body != body for hit in hits):
                continue
            if self.rng.random() < c["miss_probability"]:
                continue
            if self.rng.random() < c["wrong_kind_probability"]:
                kind = (kind + self.rng.randrange(1, 7)) % 7
            f, l = car.body.world_to_local(body.position)
            pieces.append(PieceObservation(team, kind, f+self.rng.gauss(0,c["noise_mm"]),
                          l+self.rng.gauss(0,c["noise_mm"]), 1-c["wrong_kind_probability"], now))
        self.rng.shuffle(pieces)
        return CameraFrame(now, now+c["delay_s"], tuple(pieces))

    def update(self, world, index, now):
        if self.next_time is None:
            self.next_time = now
        captured = None
        if now + 1e-10 >= self.next_time:
            captured = self.capture(world, index, now)
            self.pending.append(captured)
            self.next_time += 1/self.c["hz"]
        delivered = None
        if self.pending and self.pending[0].available_time <= now + 1e-10:
            self.delivery_tick = world.elapsed
            delivered = self.frame = self.pending.popleft()
        return captured, delivered
