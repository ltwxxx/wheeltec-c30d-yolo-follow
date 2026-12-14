"""Local, reviewable Paper-only YOLO samples from the camera's original JPEGs."""
from collections import deque
from contextlib import closing, contextmanager
import hashlib
import json
import logging
import math
from pathlib import Path
import queue
import sqlite3
import tempfile
import threading
import time
from urllib.parse import urlsplit
from uuid import uuid4
from zipfile import ZipFile

import cv2
from flask import abort, request, Response, send_file
import numpy as np


def checked_boxes(boxes, width, height):
    if not isinstance(boxes, list) or len(boxes) > 32:
        raise ValueError('框列表无效')
    for box in boxes:
        if (not isinstance(box, (list, tuple)) or len(box) != 4
                or any(type(v) not in (float, int) or not 0 <= v <= max(width, height) for v in box)):
            raise ValueError('框坐标无效')
        x1, y1, x2, y2 = box
        if not (0 <= x1 < x2 <= width and 0 <= y1 < y2 <= height and x2-x1 >= 2 and y2-y1 >= 2):
            raise ValueError('框超出画面或小于 2 像素')
    return boxes


def yolo_labels(boxes, width, height):
    lines = []
    for x1, y1, x2, y2 in checked_boxes(boxes, width, height):
        values = ((x1+x2)/(2*width), (y1+y2)/(2*height), (x2-x1)/width, (y2-y1)/height)
        lines.append('0 ' + ' '.join(f'{v:.8f}' for v in values) + '\n')
    return ''.join(lines)


class PaperDataset:
    """One transaction per photo/edit. Only reviewed samples leave this store."""
    def __init__(self, directory):
        directory = Path(directory)
        directory.mkdir(mode=0o700, parents=True, exist_ok=True)
        self.path = directory / 'paper.sqlite3'
        with self.connection() as db:
            db.execute('PRAGMA journal_mode=WAL')
            db.execute("""
                CREATE TABLE IF NOT EXISTS samples (
                    id INTEGER PRIMARY KEY, batch TEXT NOT NULL, stamp INTEGER NOT NULL UNIQUE,
                    split TEXT NOT NULL CHECK(split IN ('train','val')),
                    digest TEXT NOT NULL UNIQUE, width INTEGER NOT NULL, height INTEGER NOT NULL,
                    boxes TEXT NOT NULL, source TEXT NOT NULL, state TEXT NOT NULL DEFAULT 'pending',
                    version INTEGER NOT NULL DEFAULT 0, jpeg BLOB NOT NULL
                )
            """)
            db.execute('CREATE INDEX IF NOT EXISTS by_state ON samples(state, id)')

    @contextmanager
    def connection(self):
        with closing(sqlite3.connect(self.path)) as db, db:
            db.row_factory = sqlite3.Row
            yield db

    def add(self, batch, split, stamp, jpeg, size, boxes, source):
        width, height = size
        checked_boxes(boxes, width, height)
        with self.connection() as db:
            cur = db.execute("""
                INSERT INTO samples (batch, split, stamp, jpeg, digest, width, height, boxes, source)
                VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?) ON CONFLICT DO NOTHING
            """, (batch, split, stamp, jpeg, hashlib.sha256(jpeg).hexdigest(),
                  width, height, json.dumps(boxes), source))
            return cur.lastrowid if cur.rowcount else None

    def counts(self):
        result = dict(train=0, val=0, pending=0, excluded=0, backgrounds=0, boxes=0)
        with self.connection() as db:
            for row in db.execute('SELECT state, split, count(*) AS n FROM samples GROUP BY state, split'):
                result[row['split'] if row['state'] == 'approved' else row['state']] += row['n']
            for row in db.execute("SELECT boxes FROM samples WHERE state='approved'"):
                boxes = json.loads(row['boxes'])
                result['boxes'] += len(boxes)
                result['backgrounds'] += int(not boxes)
        return result

    def item(self, state, at):
        if state not in ('pending', 'approved', 'excluded') or at < 0:
            raise ValueError('样本范围无效')
        with self.connection() as db:
            row = db.execute("""
                SELECT id, width, height, source, split, boxes, version, state FROM samples
                WHERE state=? ORDER BY id LIMIT 1 OFFSET ?
            """, (state, at)).fetchone()
            if row:
                return dict(dict(row), boxes=json.loads(row['boxes']))

    def photo(self, key):
        with self.connection() as db:
            row = db.execute('SELECT jpeg FROM samples WHERE id=?', (key,)).fetchone()
            return row[0] if row else None

    def review(self, key, version, action, boxes):
        with self.connection() as db:
            row = db.execute('SELECT width, height, boxes FROM samples WHERE id=?', (key,)).fetchone()
            if not row or type(version) is not int:
                raise ValueError('样本或版本无效')
            if action == 'exclude':
                boxes = json.loads(row['boxes'])
            elif action == 'background':
                if boxes != []:
                    raise ValueError('请先清除所有框')
            elif action != 'accept' or not boxes:
                raise ValueError('请画框或明确标为空背景')
            checked_boxes(boxes, row['width'], row['height'])
            state = 'excluded' if action == 'exclude' else 'approved'
            return db.execute("""
                UPDATE samples SET boxes=?, state=?, version=version+1 WHERE id=? AND version=?
            """, (json.dumps(boxes), state, key, version)).rowcount == 1

    def export(self):
        output = tempfile.TemporaryFile()
        try:
            with self.connection() as db, ZipFile(output, 'w') as archive:
                db.execute('BEGIN')
                splits = {r[0] for r in db.execute("SELECT DISTINCT split FROM samples WHERE state='approved'")}
                if splits != {'train', 'val'}:
                    raise ValueError('请分别确认训练和验证样本，两个集合使用不同场景')
                archive.writestr('data.yaml', 'train: images/train\nval: images/val\nnames:\n  0: Paper\n')
                for row in db.execute("SELECT * FROM samples WHERE state='approved' ORDER BY id"):
                    name = f"{row['split']}/paper_{row['id']:06d}"
                    labels = yolo_labels(json.loads(row['boxes']), row['width'], row['height'])
                    archive.writestr(f'images/{name}.jpg', row['jpeg'])
                    archive.writestr(f'labels/{name}.txt', labels)
            output.seek(0)
            return output
        except Exception:
            output.close()
            raise


def suggestions(image, tracks):
    """YOLO and motion boxes first, then compact bright spots on the floor for review."""
    h, w = image.shape[:2]
    boxes, sources = [], []

    def append(box, source):
        x, y, r, b = [max(0, min(bound, round(v))) for v, bound in zip(box, (w, h, w, h))]
        if r-x < 2 or b-y < 2 or len(boxes) >= 12:
            return
        for left, top, right, bottom in boxes:
            common = max(0, min(r, right)-max(x, left)) * max(0, min(b, bottom)-max(y, top))
            if common > .5 * min((r-x)*(b-y), (right-left)*(bottom-top)):
                return
        boxes.append([x, y, r, b])
        if source not in sources:
            sources.append(source)

    for box, source in tracks:
        x, y, r, b = box
        if y <= 1 and r-x > 3*(b-y):
            continue  # Long bright cabinet edges occasionally scored as paper.
        append(box, source)
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    white = cv2.inRange(hsv, (0, 0, 205), (179, 65, 255))
    regions = cv2.connectedComponentsWithStats(white)[2][1:]
    for x, y, a, b, area in sorted(regions, key=lambda v: -v[4]):
        if (x < 2 or x+a >= w-1 or y+b >= h-1 or y < .62*h or min(a, b) < 5
                or not .45 < a/b < 2.3 or not 20 <= area <= .04*w*h or area <= .30*a*b):
            continue
        # A narrow strip of light directly below a dark chair base is a common false hit.
        if b <= .025*h and np.median(hsv[y-3:y, x:x+a, 2]) < 45:
            continue
        # Floor glare often has similar brightness to its surroundings.
        peak = hsv[y:y+b, x:x+a, 2].max()
        surround = hsv[y-4:y+b+4, max(0, x-4):x+a+4, 2]
        if peak >= 233 and peak >= np.median(surround) + 34:
            append((x-1, y-1, x+a+1, y+b+1), 'white')
    return boxes, '+'.join(sources) or 'scan'


class Sampler:
    """Suppress near-duplicates while retaining small targets moving across a static scene."""
    def __init__(self):
        self.recent = deque(maxlen=40)

    def select(self, jpeg, tracks):
        image = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            return
        boxes, source = suggestions(image, tracks)
        small = cv2.resize(image, (64, 48), interpolation=cv2.INTER_AREA)
        signature = np.asarray(sorted(boxes), dtype=float)
        for prev, thumb in self.recent:
            if (signature.shape == prev.shape and (not boxes or np.max(np.abs(signature-prev)) < 6)
                    and cv2.absdiff(thumb, small).mean() < 7):
                return
        self.recent.append((signature, small))
        return (image.shape[1], image.shape[0]), boxes, source


class Recorder:
    """Keep database and image processing off the shared GPU preview thread."""
    seconds = 180
    limit = 240

    def __init__(self, dataset):
        self.dataset = dataset
        self.lock = threading.Lock()
        self.batch = None
        self.split = 'train'
        self.saved = 0
        self.start_at = self.end_at = 0.
        self.last_sample = -math.inf
        self.error = ''
        self.frames = queue.Queue(maxsize=1)

    @property
    def active(self):
        return time.monotonic() < self.end_at

    def start(self, split):
        if split not in ('train', 'val'):
            raise ValueError('采集分组无效')
        with self.lock:
            if self.active:
                raise ValueError('当前正在采集')
            self.split, self.batch = split, uuid4().hex
            self.start_at = time.monotonic()
            self.last_sample = -math.inf
            self.end_at = self.start_at + self.seconds
            self.saved, self.error = 0, ''

    def stop(self):
        with self.lock:
            self.end_at = 0.

    def status(self):
        with self.lock:
            return dict(active=self.active, remaining=max(0, math.ceil(self.end_at-time.monotonic())),
                        saved=self.saved, split=self.split, error=self.error, counts=self.dataset.counts())

    def offer(self, received, stamp, jpeg, tracks, candidates, height):
        if not self.active or received < self.start_at:
            return
        # A toss can cross the view before the tracker has three observations.
        airborne = [(tuple(box), 'motion') for box in candidates
                    if .29*height < box[1] < .67*height and box[2]-box[0] >= 5 and box[3]-box[1] >= 7]
        moving = airborne or any(t.moving() for t in tracks)
        if received < self.last_sample + (.04 if moving else .25):
            return
        # Freeze boxes now. The tracker mutates the same objects on the next frame.
        boxes = [(tuple(t.box), t.source) for t in tracks]
        try:
            self.frames.put_nowait((self.batch, received, stamp, jpeg, boxes + airborne))
            self.last_sample = received
        except queue.Full:
            pass

    def run(self):
        last_batch = None
        while True:
            batch, received, stamp, jpeg, tracks = self.frames.get()
            try:
                if batch != last_batch:
                    last_batch, sampler = batch, Sampler()
                result = sampler.select(jpeg, tracks)
                with self.lock:
                    if result and self.active and self.batch == batch and received >= self.start_at:
                        if self.dataset.add(batch, self.split, stamp, jpeg, *result):
                            self.saved += 1
                        if self.saved >= self.limit:
                            self.end_at = 0.
            except Exception:
                logging.exception('纸团采集失败')
                with self.lock:
                    if batch == self.batch:
                        self.end_at = 0.
                        self.error = '采集已停止，请检查本地存储和服务日志'
            finally:
                self.frames.task_done()


def register_dataset(app, recorder, wake_camera, predict_photo=None):
    store = recorder.dataset
    app.config['MAX_CONTENT_LENGTH'] = 16384

    @app.before_request
    def local_only():
        if not request.path.startswith('/dataset/'):
            return
        if urlsplit(request.host_url).hostname not in ('127.0.0.1', 'localhost', '::1'):
            abort(403)
        origin = request.headers.get('Origin')
        if origin and origin != request.host_url.rstrip('/'):
            abort(403)
        if request.method == 'POST' and not request.is_json:
            abort(415)

    @app.errorhandler(ValueError)
    def invalid(exc):
        return {'error': str(exc)}, 400

    @app.get('/dataset/status')
    def dataset_status():
        return recorder.status()

    @app.post('/dataset/<action>')
    def capture(action):
        if action == 'start':
            recorder.start(body().get('split'))
            wake_camera()
        elif action == 'stop':
            recorder.stop()
        else:
            abort(404)
        return recorder.status()

    def body():
        data = request.get_json()
        if not isinstance(data, dict):
            raise ValueError('请求格式无效')
        return data

    @app.get('/dataset/item')
    def item():
        at = request.args.get('at', 0, type=int)
        if at > 2**31:
            abort(400)
        return {'item': store.item(request.args.get('state', 'pending'), at)}

    @app.get('/dataset/<int:key>.jpg')
    def sample(key):
        data = store.photo(key)
        if data is None:
            abort(404)
        return Response(data, mimetype='image/jpeg', headers={'Cache-Control': 'no-store'})

    @app.post('/dataset/<int:key>/predict')
    def predict(key):
        if predict_photo is None:
            return {'error': '未加载识别模型'}, 503
        data = store.photo(key)
        if data is None:
            return {'error': '找不到这张原图'}, 404
        return predict_photo(data)

    @app.post('/dataset/<int:key>/review')
    def review(key):
        data = body()
        if not store.review(key, data.get('version'), data.get('action'), data.get('boxes')):
            return {'error': '这张图已在其他窗口修改，请重新载入'}, 409
        return recorder.status()

    @app.get('/dataset/yolo.zip')
    def export():
        return send_file(store.export(), as_attachment=True, download_name='wheeltec-paper.zip',
                         mimetype='application/zip', conditional=False)
