"""Immutable camera messages and map association, independent of the plant."""
from dataclasses import dataclass
import math


@dataclass(frozen=True, slots=True)
class PieceObservation:
    team: int
    kind: int
    forward_mm: float
    lateral_mm: float
    confidence: float
    timestamp: float


@dataclass(frozen=True, slots=True)
class CameraFrame:
    timestamp: float
    available_time: float
    pieces: tuple


@dataclass(frozen=True, slots=True)
class PieceTrack:
    track_id: int
    team: int
    kind: int
    x: float
    y: float
    timestamp: float
    observation: PieceObservation | None = None


class PieceMap:
    """Match each detection at most once per frame, using its capture-time Nav."""
    def __init__(self):
        self.tracks = {}
        self.next_id = 1

    def expire(self, now):
        self.tracks = {i: t for i, t in self.tracks.items() if now - t.timestamp <= 1.0}

    def observe(self, frame, pose, now):
        self.expire(now)
        if pose is None or now - frame.timestamp > 1.0:
            return
        x, y, h = pose
        points = [(x + p.forward_mm*math.cos(h) - p.lateral_mm*math.sin(h),
                   y + p.forward_mm*math.sin(h) + p.lateral_mm*math.cos(h), p) for p in frame.pieces]
        candidates = sorted((math.hypot(tx-t.x, ty-t.y), j, i)
                            for j, (tx, ty, p) in enumerate(points)
                            for i, t in self.tracks.items() if t.team == p.team)
        assigned, used = {}, set()
        for distance, j, i in candidates:
            if distance <= 90 and j not in assigned and i not in used:
                assigned[j] = i
                used.add(i)
        for j, (tx, ty, p) in enumerate(points):
            i = assigned.get(j)
            if i is None:
                i = self.next_id
                self.next_id += 1
            self.tracks[i] = PieceTrack(i, p.team, p.kind, tx, ty, frame.timestamp, p)
