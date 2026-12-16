"""Local RTX paper tracker. The only vehicle operation is reading a color stream."""
import argparse
from collections import deque
from dataclasses import dataclass
import hashlib
from http.client import HTTPException
import io
import json
import logging
from pathlib import Path
import threading
import time
from urllib.request import ProxyHandler, build_opener

from flask import Flask, Response, render_template
import numpy as np
from PIL import Image, ImageDraw

from edge_detector import FloorObjectDetector
from paper_dataset import PaperDataset, Recorder, register_dataset
from paper_motion import PaperMotion
from paper_tracking import PaperSearch, PaperTracker
from runtime_paths import TEMPLATES_DIR


class CudaPaperDetector(FloorObjectDetector):
    """Serialize camera and photo inference on a graph with shared GPU buffers."""
    paper_only = False
    threshold = .25

    def __init__(self, model):
        import onnxruntime as ort

        options = {'cudnn_conv_algo_search': 'HEURISTIC', 'use_tf32': '1', 'enable_cuda_graph': '1'}
        super().__init__(model, providers=[('CUDAExecutionProvider', options), 'CPUExecutionProvider'])
        if self.session.get_providers()[0] != 'CUDAExecutionProvider':
            raise RuntimeError('需要 ONNX Runtime CUDA 和可用的 NVIDIA GPU')
        output = self.session.get_outputs()[0]
        self.model_info = {
            'paper_only': self.paper_only, 'class_id': self.names.index('Paper'),
            'threshold': self.threshold, 'width': self.width, 'height': self.height,
            'sha256': hashlib.sha256(Path(model).read_bytes()).hexdigest(),
            'provider': self.session.get_providers()[0],
        }
        self.input_buffer = ort.OrtValue.ortvalue_from_shape_and_type(
            (1, 3, self.height, self.width), np.float32, 'cuda', 0)
        self.output_buffer = ort.OrtValue.ortvalue_from_shape_and_type(output.shape, np.float32, 'cuda', 0)
        self.binding = self.session.io_binding()
        self.binding.bind_ortvalue_input(self.input, self.input_buffer)
        self.binding.bind_ortvalue_output(output.name, self.output_buffer)
        self.graph_lock = threading.Lock()

    def _predict(self, blob):
        with self.graph_lock:
            self.input_buffer.update_inplace(blob)
            self.session.run_with_iobinding(self.binding)
            return self.binding.copy_outputs_to_cpu()[0]

    def predict_photo(self, data):
        with Image.open(io.BytesIO(data)) as source:
            image = source.convert('RGB')
        candidates = self.paper_candidates(image)
        return {'model': self.model_info, 'detections': [
            box for box in candidates if box['confidence'] >= self.threshold
        ]}


class PaperOnlyDetector(CudaPaperDetector):
    """Use the single-class field model on the full frame as evaluated offline."""
    names = ('Paper',)
    paper_only = True
    threshold = .45
    suppress_fragments = False

    def __init__(self, model):
        super().__init__(model)
        metadata = self.session.get_modelmeta().custom_metadata_map
        self.suppress_fragments = metadata.get('wheeltec.paper_fragments') == 'v1'
        if self.suppress_fragments:
            self.model_info['paper_fragments'] = 'v1'

    @staticmethod
    def _is_fragment(candidate, parent):
        """Catch a weaker box around part of a ball when its IoU is small."""
        if parent['confidence'] - candidate['confidence'] < .08:
            return False
        x, y, r, s = candidate['xyxy']
        a, b, c, d = parent['xyxy']
        area = (r - x) * (s - y)
        if area > .35 * (c - a) * (d - b):
            return False
        overlap = max(0, min(r, c) - max(x, a)) * max(0, min(s, d) - max(y, b))
        return overlap >= .65 * area

    def paper_candidates(self, image):
        # _boxes returns positive-area boxes in descending confidence order.
        kept = []
        for _, box in self._boxes(image, len(self.names), confidence=self.threshold,
                                  iou_threshold=.45, only_class=0):
            if self.suppress_fragments and any(self._is_fragment(box, other) for other in kept):
                continue
            kept.append(box)
        return kept


def read_camera_frame(stream):
    if stream.readline(96).strip() != b'--color':
        raise ValueError('相机视频流已中断')
    headers = {}
    for _ in range(12):
        line = stream.readline(256)
        if line == b'\r\n':
            break
        key, separator, value = line.partition(b':')
        if not separator or not line.endswith(b'\r\n'):
            raise ValueError('相机帧头无效')
        headers[key.strip().lower()] = value.strip()
    length = int(headers.get(b'content-length', b'0'))
    sequence = int(headers.get(b'x-sequence', b'0'))
    stamp = int(headers.get(b'x-stamp-ns', b'0'))
    if not 0 < length <= 2_000_000 or sequence < 1 or stamp < 1:
        raise ValueError('相机帧长度或采样编号无效')
    payload = stream.read(length)
    if len(payload) != length or stream.read(2) != b'\r\n':
        raise ValueError('相机帧不完整')
    return sequence, stamp, payload


def jpeg(image):
    buffer = io.BytesIO()
    image.save(buffer, format='JPEG', quality=80)
    return buffer.getvalue()


def annotate(image, tracks):
    draw = ImageDraw.Draw(image)
    for track in tracks:
        trail = [(round(x), round(y)) for _, x, y in track.points]
        if len(trail) > 1:
            draw.line(trail, fill='#fed25e', width=2)
        left, top, right, bottom = map(round, track.box)
        semantic = track.source == 'yolo'
        label = f'#{track.identifier} {track.confidence:.0%}' if semantic else f'#{track.identifier} MOTION'
        draw.rectangle((left - 1, top - 1, right + 1, bottom + 1), outline='#18251d', width=5)
        draw.rectangle((left, top, right, bottom), outline='#abff3b' if semantic else '#ffae40', width=3)
        draw.text((left, max(0, top - 15)), label,
                  fill='white', stroke_width=1, stroke_fill='black')
    return jpeg(image)


@dataclass(frozen=True)
class Result:
    sequence: int
    stamp: int
    received: float
    jpeg: bytes
    tracks: list


def rate(samples, value=None):
    if len(samples) < 2:
        return 0.
    elapsed = samples[-1][0] - samples[0][0]
    count = len(samples) - 1 if value is None else samples[-1][value] - samples[0][value]
    return round(count / elapsed, 1) if elapsed > 0 else 0.


class Pipeline:
    def __init__(self, detector, source, recorder=None):
        self.detector = detector
        self.source = source
        self.recorder = recorder
        self.opener = build_opener(ProxyHandler({}))
        self.condition = threading.Condition()
        self.lease = 0.
        self.epoch = 0
        self.frame = self.result = None
        self.last_boxed = None
        self.error = ''
        self.arrivals = deque(maxlen=120)
        self.outputs = deque(maxlen=70)
        self.skipped = self.transport_skipped = 0
        self.waiting_jpeg = jpeg(Image.new('RGB', (320, 240), '#192c27'))

    def start(self):
        tasks = [self.receive, self.process]
        if self.recorder:
            tasks.append(self.recorder.run)
        for task in tasks:
            threading.Thread(target=task, daemon=True, name=task.__name__).start()

    def wake_camera(self):
        with self.condition:
            self.condition.notify_all()

    def subscribed(self):
        return self.lease > time.monotonic() or bool(self.recorder and self.recorder.active)

    def reset(self, error=''):
        with self.condition:
            self.epoch += 1
            self.frame = self.result = self.last_boxed = None
            self.error = error
            self.arrivals.clear()
            self.outputs.clear()
            self.skipped = self.transport_skipped = 0
            self.condition.notify_all()

    def receive(self):
        while True:
            with self.condition:
                self.condition.wait_for(self.subscribed)
            try:
                with self.opener.open(self.source, timeout=2) as stream:
                    if stream.headers.get_content_type() != 'multipart/x-mixed-replace':
                        raise ValueError('相机响应格式无效')
                    while True:
                        seq, stamp, data = read_camera_frame(stream)
                        now = time.monotonic()
                        with self.condition:
                            if not self.subscribed():
                                break
                            if self.arrivals:
                                _, last_seq, last_stamp = self.arrivals[-1]
                                if seq < last_seq or stamp < last_stamp:
                                    self.reset()
                                elif seq == last_seq or stamp == last_stamp:
                                    continue
                                else:
                                    self.transport_skipped += seq - last_seq - 1
                            self.arrivals.append((now, seq, stamp))
                            self.frame = (self.epoch, seq, stamp, now, data)
                            self.condition.notify_all()
            except (OSError, ValueError, HTTPException) as exc:
                self.reset(str(exc))
                time.sleep(.5)
            else:
                self.reset()

    def process(self):
        previous_epoch, previous_seq = -1, 0
        while True:
            with self.condition:
                self.condition.wait_for(lambda: self.frame and self.frame[:2] != (previous_epoch, previous_seq))
                epoch, seq, stamp, received, data = self.frame
            if epoch != previous_epoch:
                tracker = PaperTracker()
                motion = PaperMotion()
                search = None if self.detector.paper_only else PaperSearch(self.detector)
                previous_seq = seq - 1
            skipped = seq - previous_seq - 1
            previous_epoch, previous_seq = epoch, seq
            try:
                with Image.open(io.BytesIO(data)) as source:
                    image = source.convert('RGB')
                started = time.monotonic()
                sample_at = stamp * 1e-9
                boxes = (search.detect(image, sample_at) if search is not None
                         else self.detector.paper_candidates(image))
                inferred = time.monotonic()
                moving = motion.candidates(image, sample_at)
                tracks = tracker.update(boxes, image.size, sample_at, moving)
                visible = [{'id': t.identifier, 'x': round(t.points[-1][1], 1), 'y': round(t.points[-1][2], 1),
                            'source': t.source, 'confidence': round(t.confidence, 3) if t.confidence is not None else None}
                           for t in tracks]
                result = Result(seq, stamp, received, annotate(image, tracks), visible)
            except Exception as exc:
                logging.exception('纸团识别失败')
                with self.condition:
                    if epoch == self.epoch:
                        self.result = None
                        self.error = str(exc)
                        self.condition.notify_all()
                time.sleep(.25)
                continue
            now = time.monotonic()
            with self.condition:
                if epoch != self.epoch or now - received > .5:
                    continue
                if self.recorder:
                    self.recorder.offer(received, stamp, data, tracks, moving, image.height)
                self.skipped += skipped
                self.outputs.append((now, (inferred - started) * 1000, (now - received) * 1000, stamp * 1e-9))
                self.error = ''
                self.result = result
                if visible:
                    self.last_boxed = result
                self.condition.notify_all()

    def snapshot(self):
        with self.condition:
            now = time.monotonic()
            current = self.result
            if not current or now - current.received >= .5:
                return {'error': '等待相机恢复后再定格'}, 503
            result = self.last_boxed
            if result is None or now - result.received > 5:
                result = current
            return Response(result.jpeg, mimetype='image/jpeg', headers={
                'Cache-Control': 'no-store', 'X-Sequence': str(result.sequence),
                'X-Paper-Tracks': json.dumps(result.tracks, separators=(',', ':')),
            })

    def _preview(self, now):
        current = self.result
        if not current or now - current.received >= .5:
            return None
        boxed = self.last_boxed
        if (not current.tracks and boxed and 0 <= current.stamp - boxed.stamp < 75_000_000
                and now - boxed.received < .075):
            # Hold the actual image and its own annotation across a brief dropout.
            return boxed
        return current

    def status(self):
        with self.condition:
            now = time.monotonic()
            result = self._preview(now)
            online = result is not None
            arrivals = list(self.arrivals) if self.arrivals and now - self.arrivals[-1][0] < .5 else []
            samples = list(self.outputs) if online else []
            source = [(stamp * 1e-9, seq) for _, seq, stamp in arrivals]
            return dict(online=online, error=self.error, model=getattr(self.detector, 'model_info', None),
                        camera_fps=rate(source, 1),
                        received_fps=rate(source), tracked_fps=rate([(s[3],) for s in samples]),
                        inference_ms=round(samples[-1][1], 1) if samples else None,
                        processing_ms=round(samples[-1][2], 1) if samples else None,
                        sequence=result.sequence if online else None, tracks=result.tracks if online else [],
                        source_to_result_skipped=self.skipped, transport_skipped=self.transport_skipped)

    def stream(self):
        previous = None
        displayed = None
        while True:
            with self.condition:
                self.lease = time.monotonic() + 2
                self.condition.notify_all()
                self.condition.wait_for(lambda: self.result is not previous, timeout=.4)
                previous = self.result
                result = self._preview(time.monotonic())
                if result:
                    if result is displayed:
                        continue
                    data, seq, stamp, tracks = result.jpeg, result.sequence, result.stamp, result.tracks
                else:
                    data, seq, stamp, tracks = self.waiting_jpeg, 0, 0, []
                displayed = result
            header = (f'--paper\r\nContent-Type: image/jpeg\r\nContent-Length: {len(data)}\r\n'
                      f'X-Sequence: {seq}\r\nX-Stamp-Ns: {stamp}\r\n'
                      f'X-Paper-Tracks: {json.dumps(tracks, separators=(",", ":"))}\r\n\r\n')
            yield header.encode('ascii') + data + b'\r\n'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', type=Path, required=True)
    parser.add_argument('--paper-only', action='store_true', help='Use a single-class ONNX with 0 Paper')
    parser.add_argument('--source', default='http://127.0.0.1:8769/camera/color.mjpg')
    parser.add_argument('--port', type=int, default=8770)
    parser.add_argument('--data-dir', type=Path,
                        default=Path.home()/'.local/share/wheeltec-paper-track/datasets')
    args = parser.parse_args()
    detector = (PaperOnlyDetector if args.paper_only else CudaPaperDetector)(args.model)
    detector.paper_candidates(Image.new('RGB', (320, 240)))
    recorder = Recorder(PaperDataset(args.data_dir))
    pipe = Pipeline(detector, args.source, recorder)
    pipe.start()
    app = Flask(__name__, template_folder=str(TEMPLATES_DIR))
    register_dataset(app, recorder, pipe.wake_camera, detector.predict_photo)
    app.add_url_rule('/', view_func=lambda: render_template('paper.html'), endpoint='page')
    app.add_url_rule('/status', view_func=pipe.status)
    app.add_url_rule('/snapshot.jpg', view_func=pipe.snapshot)
    app.add_url_rule('/stream.mjpg', view_func=lambda: Response(pipe.stream(),
                     content_type='multipart/x-mixed-replace; boundary=paper',
                     headers={'Cache-Control': 'no-store'}), endpoint='stream')
    app.run(host='127.0.0.1', port=args.port, threaded=True, use_reloader=False)


if __name__ == '__main__':
    main()
