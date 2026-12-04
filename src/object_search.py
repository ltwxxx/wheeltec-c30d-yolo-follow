"""Grounding results and aligned sensor evidence for a single robot-owned search."""

from collections import OrderedDict
from dataclasses import dataclass
import math

import numpy as np

from follow_settings import SETTINGS


def boxes_from_model(boxes):
    if not isinstance(boxes, list) or len(boxes) > 8:
        raise ValueError("候选框数量无效")
    result = []
    for box in boxes:
        if (
            not isinstance(box, list)
            or len(box) != 4
            or any(type(x) is not int or not 0 <= x <= 1000 for x in box)
        ):
            raise ValueError("目标框坐标无效")
        x1, y1, x2, y2 = box
        if x2 <= x1 or y2 <= y1:
            raise ValueError("目标框面积无效")
        if box not in result:
            result.append(box)
    return result


def overlap(a, b):
    w = max(0, min(a[2], b[2]) - max(a[0], b[0]))
    h = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = w * h
    area = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1])
    return inter / (area - inter)


def target_range(sensors, box):
    """Return camera-axis depth minus the bumper offset. Disputed surfaces stay unknown."""
    if sensors is None or not SETTINGS.geometry_verified or SETTINGS.camera_to_front_m is None:
        return None, None
    x1, y1, x2, y2 = np.array(box) / 1000
    lidar = sensors.lidar
    clusters = lidar.clusters if lidar else ()
    matched = [c['distance_m'] for c in clusters if x1 <= c['u'] <= x2 and y1 <= c['v'] <= y2]
    depth = sensors.depth_mm
    if depth is None or sensors.gap_ms is None or sensors.gap_ms > 60:
        narrow = [
            c
            for c in clusters
            if x1 <= c['u_min'] <= c['u_max'] <= x2
            and y1 <= c['v'] <= y2
            and c['count'] >= 5
            and c['spread_m'] <= 0.12
        ]
        if len(narrow) == len(matched) == 1:
            distance = narrow[0]['distance_m']
            background = [
                c['distance_m']
                for c in clusters
                if y1 <= c['v'] <= y2
                and (x1 - (x2 - x1) / 2 <= c['u'] < x1 or x2 < c['u'] <= x2 + (x2 - x1) / 2)
            ]
            if background and min(background) > distance + 0.18:
                return round(distance - SETTINGS.camera_to_front_m, 3), 'lidar'
        return None, None
    h, w = depth.shape
    dx, dy = 0.18 * (x2 - x1), 0.18 * (y2 - y1)
    roi = depth[math.ceil(h * (y1 + dy)) : int(h * (y2 - dy)), math.ceil(w * (x1 + dx)) : int(w * (x2 - dx))]
    valid = roi[(roi >= 100) & (roi <= 5000)]
    if valid.size < max(12, roi.size * 0.5):
        return None, None
    lo, hi = np.percentile(valid, [25, 75]) / 1000
    if hi - lo > 0.15:
        return None, None
    distance = float(np.median(valid)) / 1000
    if matched:
        if any(abs(value - distance) > 0.15 for value in matched):
            return None, None
        source = 'lidar_depth'
        distance = min(distance, min(matched))
    else:
        # If the whole box sees the wall behind a chair, depth uniformity alone proves nothing.
        side = max(2, round(w * (x2 - x1) * 0.15))
        row = slice(max(0, int(h * (y1 + dy))), min(h, math.ceil(h * (y2 - dy))))
        vicinity = np.concatenate(
            (
                depth[row, max(0, int(w * x1) - side) : int(w * x1)].ravel(),
                depth[row, math.ceil(w * x2) : min(w, math.ceil(w * x2) + side)].ravel(),
            )
        )
        background = vicinity[vicinity > 0]
        if background.size < 8 or np.median(background) / 1000 < distance + 0.15:
            return None, None
        source = 'depth'
    return round(distance - SETTINGS.camera_to_front_m, 3), source


@dataclass
class Evidence:
    at: float
    jpeg: str
    sensors: object


class ObjectSearch:
    def __init__(self):
        self.begin(None, '')

    def begin(self, session, query):
        self.session = session
        self.query = query
        self.issued = OrderedDict()
        self.last_at = -math.inf
        self.photo = None
        self.photos = OrderedDict()
        self.boxes = []
        self.phase = 'waiting'
        self.last_id = None
        self.anchor = None
        self.selected = False
        self.interpretation = ''
        self.accepted_interpretation = ''
        self.distance = self.source = self.latency = self.previous_distance = None
        self.reason = '等待新画面'

    def active(self, session):
        return bool(session and self.session == session)

    def issue(self, frame, sensors):
        if self.phase == 'ambiguous':
            return False
        key = frame['observation_id']
        self.issued[key] = Evidence(frame['captured_at'], frame['jpeg'], sensors)
        while len(self.issued) > 8:
            self.issued.popitem(last=False)
        return True

    def select(self, identifier, index, now):
        if (
            self.phase != 'ambiguous'
            or identifier != self.last_id
            or type(index) is not int
            or not 0 <= index < len(self.boxes)
        ):
            raise ValueError('请在当前候选照片中选择')
        self.anchor = self.boxes[index]
        self.selected = True
        self.accepted_interpretation = self.interpretation
        self.phase, self.reason = 'candidate', '已选择候选，等待新画面重新确认'
        self.issued.clear()
        self.last_at = now
        self.previous_distance = None

    def apply(self, identifier, boxes, now, inference_ok, interpretation=''):
        sample = self.issued.get(identifier) if isinstance(identifier, str) else None
        if not sample or sample.at <= self.last_at or now - sample.at > 2 or self.phase == 'ambiguous':
            raise ValueError('找物观测已失效')
        boxes = boxes_from_model(boxes)
        if not isinstance(interpretation, str) or len(interpretation) > 100:
            raise ValueError('视觉名称无效')
        interpretation = interpretation.strip()
        if inference_ok and self.accepted_interpretation and interpretation != self.accepted_interpretation:
            raise ValueError('已选择的视觉名称发生变化')
        previous_at = self.last_at
        self.last_at, self.last_id = sample.at, identifier
        self.photo = sample.jpeg
        self.photos[identifier] = sample.jpeg
        while len(self.photos) > 3:
            self.photos.popitem(last=False)
        self.boxes = boxes
        self.interpretation = interpretation if boxes else self.accepted_interpretation
        self.distance = self.source = None
        self.latency = round((now - sample.at) * 1000)
        if not inference_ok or not boxes:
            self.phase = 'missing' if inference_ok else 'error'
            self.reason = '当前画面未看到目标' if inference_ok else '模型结果无效，等待重试'
            self.anchor = self.previous_distance = None
            self.selected = False
            return
        candidates = boxes
        if self.selected and self.anchor:
            candidates = [box for box in boxes if overlap(self.anchor, box) >= 0.5]
        if len(candidates) != 1 or (interpretation and not self.selected):
            self.phase, self.reason = 'ambiguous', '请点选目标，或补充描述'
            if interpretation:
                self.reason = '找到了可能符合你描述的物体，请点选对应的框或修改描述'
            self.anchor = self.previous_distance = None
            self.selected = False
            self.issued.clear()
            return
        box = candidates[0]
        stable = self.anchor is not None and overlap(self.anchor, box) >= 0.5 and sample.at - previous_at <= 2
        if (
            not stable
            and self.anchor is not None
            and (box[2] - box[0]) < 100
            and sample.at - previous_at <= 2
        ):
            # A few pixels of jitter can shift a narrow bottle substantially in IoU.
            a = self.anchor
            width = min(box[2] - box[0], a[2] - a[0])
            stable = (
                overlap(a, box) >= 0.30
                and abs((a[0] + a[2] - box[0] - box[2]) / 2) <= min(15, width * 0.4)
                and abs((a[1] + a[3] - box[1] - box[3]) / 2) <= 25
            )
        distance, source = target_range(sample.sensors, box)
        if (
            stable
            and distance is not None
            and self.previous_distance is not None
            and abs(distance - self.previous_distance) <= 0.12
        ):
            self.distance, self.source = distance, source
        self.previous_distance, self.anchor = distance, box
        self.phase = 'confirmed' if stable else 'candidate'
        self.reason = (
            ('已找到，距离未确认' if self.distance is None else '已确认目标与距离')
            if stable
            else '发现候选，等待第二帧确认'
        )

    def expire(self, now):
        if self.phase not in ('waiting', 'ambiguous', 'stale') and now - self.last_at > 3:
            self.phase, self.reason = 'stale', '观测过期，等待新画面'
            self.photo = self.last_id = self.anchor = self.previous_distance = None
            self.source = self.distance = self.latency = None
            self.boxes = []
            self.photos.clear()
            self.selected = False

    def status(self):
        return dict(
            session_id=self.session,
            query=self.query,
            interpretation=self.interpretation,
            phase=self.phase,
            reason=self.reason,
            observation_id=self.last_id,
            boxes=self.boxes,
            target_box=self.anchor,
            distance_m=self.distance,
            source=self.source,
            latency_ms=self.latency,
        )
