"""Associate camera observations of paper balls. Positions are in image pixels."""
from collections import deque
from dataclasses import dataclass, field
import math


@dataclass
class PaperTrack:
    identifier: int
    at: float = 0.
    box: tuple = ()
    velocity: tuple = (0., 0.)
    points: deque = field(default_factory=lambda: deque(maxlen=32))
    confidence: float | None = None
    source: str = 'yolo'
    recognized: bool = False

    def observe(self, detection, center, at):
        if self.points:
            dt = at - self.at
            x, y = self.points[-1][1:]
            measured = ((center[0] - x) / dt, (center[1] - y) / dt)
            weight = 1. if len(self.points) == 1 else .65
            self.velocity = tuple(weight * v + (1 - weight) * old for v, old in zip(measured, self.velocity))
        self.at, self.box = at, detection['xyxy']
        self.confidence = detection['confidence']
        self.source = detection.get('source', 'yolo')
        if self.source == 'yolo':
            self.recognized |= self.confidence >= .25
            if not self.recognized:
                self.source, self.confidence = 'motion', None
        self.points.append((at, *center))
        while self.points[0][0] < at - .45:
            self.points.popleft()

    def moving(self):
        recent = [(x, y) for stamp, x, y in self.points if stamp >= self.at - .14]
        if len(recent) < 3:
            return False
        travel = sum(math.dist(a, b) for a, b in zip(recent, recent[1:]))
        span = math.dist(recent[0], recent[-1])
        return span >= 7 and span >= .78 * travel


class PaperTracker:
    def __init__(self):
        self.tracks = {}
        self.next_id = 1
        self.last_at = None

    def update(self, detections, size, at, motion_boxes=()):
        if self.last_at is not None and at <= self.last_at:
            self.tracks.clear()
        self.last_at = at
        self.tracks = {i: t for i, t in self.tracks.items() if at - t.at <= .15}
        # Give a semantic observation priority over the same moving region.
        detections = list(detections)
        centers = [((b[0] + b[2]) / 2, (b[1] + b[3]) / 2) for b in (d['xyxy'] for d in detections)]
        yolo_count = len(detections)
        for left, top, right, bottom in motion_boxes:
            center = ((left + right) / 2, (top + bottom) / 2)
            if any(math.dist(center, point) < .55 * max(right - left, bottom - top)
                   for point in centers[:yolo_count]):
                continue
            centers.append(center)
            detections.append({'xyxy': (left, top, right, bottom), 'confidence': None, 'source': 'motion'})
        diagonal = math.hypot(*size)
        pairs = []
        for i, track in self.tracks.items():
            dt = at - track.at
            _, x, y = track.points[-1]
            vx, vy = track.velocity
            estimate = (x + vx * dt, y + vy * dt)
            left, top, right, bottom = track.box
            box_size = math.hypot(right - left, bottom - top)
            reach = min(.32 * diagonal, .65 * box_size + diagonal * (.035 + 2 * dt))
            for j, center in enumerate(centers):
                motion = j >= yolo_count
                gate = min(reach, .48 * box_size + diagonal * (.01 + dt)) if motion else reach
                distance = math.dist(estimate, center)
                if not motion and not track.recognized:
                    # At impact a ball can stop or bounce within its last observed box.
                    gate = min(gate, .65 * box_size + diagonal * (.02 + dt))
                    distance = min(distance, math.dist((x, y), center) + .15 * box_size)
                if distance <= gate:
                    provisional = not motion and not track.recognized and len(track.points) < 3
                    pairs.append((motion, provisional, distance / gate, i, j))
        used, matched = set(), set()
        for _, _, _, i, j in sorted(pairs):
            if i not in used and j not in matched:
                self.tracks[i].observe(detections[j], centers[j], at)
                used.add(i)
                matched.add(j)
        for j, detection in enumerate(detections):
            if j not in matched and (j >= yolo_count or detection['confidence'] >= .25):
                track = PaperTrack(self.next_id)
                track.observe(detection, centers[j], at)
                self.tracks[self.next_id] = track
                self.next_id += 1
        return [track for track in self.tracks.values()
                if track.at == at and (track.source == 'yolo' or track.moving())]
