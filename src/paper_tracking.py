"""Associate camera observations of paper balls. Positions are in image pixels."""
from collections import deque
from dataclasses import dataclass, field
import math


class PaperSearch:
    """Check overlapping crops when the full frame misses small paper objects."""
    def __init__(self, detector):
        self.detector = detector
        self.size = self.last_at = self.active = None
        self.tiles = []
        self.cursor = 0
        self.next_crop = self.next_full = self.last_hit = 0.

    def _reset(self, size):
        width, height = size
        w, h = max(1, width // 2), max(1, round(height * 5 / 12))
        xs = [(width - w) // 2, 0, width - w]
        ys = [height - h, (height - h) // 2, 0]
        self.tiles = [(x, y, x + w, y + h) for y in ys for x in xs]
        self.size, self.active, self.cursor = size, None, 0
        self.next_crop = self.next_full = 0.

    def _crop(self, image, tile):
        left, top, right, bottom = tile
        results = []
        for box in self.detector.paper_candidates(image.crop(tile)):
            x1, y1, x2, y2 = box['xyxy']
            if ((left and x1 <= 1) or (top and y1 <= 1)
                    or (right < image.width and x2 >= right - left - 1)
                    or (bottom < image.height and y2 >= bottom - top - 1)):
                continue
            results.append(dict(box, xyxy=[x1 + left, y1 + top, x2 + left, y2 + top]))
        return results

    @staticmethod
    def _merge(full, detail):
        # The detector already applied NMS within each view.
        full_count = len(full)
        for box in detail:
            x1, y1, x2, y2 = box['xyxy']
            for index, other in enumerate(full[:full_count]):
                a, b, c, d = other['xyxy']
                overlap = max(0, min(x2, c) - max(x1, a)) * max(0, min(y2, d) - max(y1, b))
                if overlap > .55 * min((x2 - x1) * (y2 - y1), (c - a) * (d - b)):
                    if box['confidence'] > other['confidence']:
                        full[index] = box
                    break
            else:
                full.append(box)
        return full

    def detect(self, image, at):
        if self.size != image.size or self.last_at is None or not 0 < at - self.last_at <= .5:
            self._reset(image.size)
        self.last_at = at
        if self.active is not None:
            detail = self._crop(image, self.active)
            if detail:
                self.last_hit = at
            elif at - self.last_hit > .16:
                self.active = None
            if self.active is not None and at < self.next_full:
                return detail
            self.next_full = at + .12
            return self._merge(self.detector.paper_candidates(image), detail)

        full = self.detector.paper_candidates(image)
        if any(box['confidence'] >= .25 for box in full) or at < self.next_crop:
            return full
        self.next_crop = at + .085
        tile = self.tiles[self.cursor]
        self.cursor = (self.cursor + 1) % len(self.tiles)
        detail = self._crop(image, tile)
        if any(box['confidence'] >= .25 for box in detail):
            self.active, self.last_hit, self.next_full = tile, at, at + .12
        return self._merge(full, detail)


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

    def visible(self, size):
        if self.source == 'yolo':
            return True
        if not self.moving():
            return False
        if self.recognized:
            return True

        # Reject tiny highlights and isolated jumps between stationary patches.
        # Keep their observations for association if YOLO confirms a ball later.
        x1, y1, x2, y2 = self.box
        if min(x2 - x1, y2 - y1) < .015 * min(size):
            return False
        min_speed = .2 * math.hypot(*size)
        for i in (-2, -1):
            previous, x, y = self.points[i - 1]
            current, u, v = self.points[i]
            dt = current - previous
            if dt > .075 or math.hypot(u - x, v - y) < max(1.5, min_speed * dt):
                return False
        return True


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
                if track.at == at and track.visible(size)]
