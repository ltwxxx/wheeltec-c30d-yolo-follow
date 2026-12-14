import io
from types import SimpleNamespace
from zipfile import ZipFile

import numpy as np
import pytest
from flask import Flask
from PIL import Image, ImageDraw

from paper_dataset import PaperDataset, Recorder, Sampler, register_dataset, yolo_labels
from paper_stream import PaperOnlyDetector, Pipeline, jpeg


def frame(x=100):
    image = Image.new('RGB', (320, 240), (90, 90, 90))
    if x:
        ImageDraw.Draw(image).ellipse((x, 171, x+14, 181), fill='white')
    return jpeg(image)


def test_labels_use_normalized_center_and_independent_dimensions():
    lines = yolo_labels([[0, 0, 80, 120], [240, 120, 320, 240]], 320, 240).splitlines()
    assert lines == ['0 0.12500000 0.25000000 0.25000000 0.50000000',
                     '0 0.87500000 0.75000000 0.25000000 0.50000000']
    for box in ([-1, 0, 10, 10], [0, 0, 100, 241], [1, 2, 2, 10], [8, 1, 7, 2],
                [0, 0, float('nan'), 5], [0, 0, '5', 6], [True, 3, 6, 8], [1, 2, 3]):
        with pytest.raises(ValueError):
            yolo_labels([box], 320, 240)


def test_sampler_recovers_small_white_target_and_keeps_toss_but_skips_repeats():
    sampler = Sampler()
    size, boxes, source = sampler.select(frame(), [])
    assert size == (320, 240) and source == 'white' and len(boxes) == 1
    assert boxes[0][0] <= 101 and boxes[0][2] >= 114
    assert sampler.select(frame(101), []) is None
    left = [140, 170, 155, 182]
    right = [184, 72, 197, 90]
    assert sampler.select(frame(140), [(left, 'yolo'), (right, 'motion')])[1] == [left, right]
    assert sampler.select(frame(None), [])[1] == []


def test_thin_bright_gap_below_chair_does_not_create_paper_boxes():
    image = Image.new('RGB', (320, 240), (80, 80, 80))
    draw = ImageDraw.Draw(image)
    draw.rectangle((10, 120, 80, 155), fill='black')
    draw.rectangle((26, 156, 35, 160), fill='white')
    assert Sampler().select(jpeg(image), [])[1] == []


def test_no_unreviewed_or_excluded_data_in_archive(tmp_path):
    store = PaperDataset(tmp_path)
    data = frame()
    one = store.add('A', 'train', 10, data, (320, 240), [], 'scan')
    assert not store.add('B', 'val', 11, data, (320, 240), [], 'scan')
    assert not store.add('B', 'val', 10, frame(115), (320, 240), [], 'scan')
    two = store.add('B', 'val', 12, frame(None), (320, 240), [], 'scan')
    three = store.add('C', 'train', 13, frame(192), (320, 240), [], 'scan')
    store.add('D', 'train', 14, frame(180), (320, 240), [], 'scan')
    with pytest.raises(ValueError):
        store.review(one, 0, 'accept', [])
    with pytest.raises(ValueError):
        store.review(one, 0, 'background', [[3, 4, 8, 9]])
    assert store.review(one, 0, 'accept', [[100, 171, 115, 182]])
    assert not store.review(one, 0, 'exclude', [])
    with pytest.raises(ValueError):
        store.export()
    assert store.review(two, 0, 'background', [])
    assert store.review(three, 0, 'exclude', [])
    assert PaperDataset(tmp_path).counts() == dict(train=1, val=1, boxes=1, backgrounds=1, pending=1, excluded=1)
    with store.export() as stream, ZipFile(stream) as z:
        assert len(z.namelist()) == 5
        assert z.read('images/train/paper_000001.jpg') == data
        assert z.read('labels/train/paper_000001.txt').startswith(b'0 ')
        assert z.read('labels/val/paper_000002.txt') == b''
        assert b'0: Paper' in z.read('data.yaml')


def test_api_keeps_camera_lease_separate_and_guards_edits(tmp_path):
    store = PaperDataset(tmp_path)
    recorder = Recorder(store)
    pipe = Pipeline(None, 'unused', recorder)
    app = Flask(__name__)
    register_dataset(app, recorder, pipe.wake_camera)
    client = app.test_client()
    assert not pipe.subscribed()
    assert client.post('/dataset/start', data='{}').status_code == 415
    assert client.post('/dataset/start', json={}, headers={'Origin': 'http://untrusted.test'}).status_code == 403
    assert client.get('/dataset/status', headers={'Host': 'untrusted.test'}).status_code == 403
    assert client.post('/dataset/start', json={'split': 'wrong'}).status_code == 400
    assert client.post('/dataset/start', json={'split': 'train'}).json['active']
    assert pipe.subscribed() and not pipe.lease
    assert client.post('/dataset/start', json={'split': 'val'}).status_code == 400
    assert not client.post('/dataset/stop', json={}).json['active']
    assert not pipe.subscribed()
    key = store.add('A', 'train', 10, frame(), (320, 240), [], 'scan')
    assert client.get('/dataset/item').json['item']['id'] == key
    assert client.get(f'/dataset/{key}.jpg').data == frame()
    payload = {'action': 'accept', 'version': 0, 'boxes': [[100, 171, 115, 182]]}
    url = f'/dataset/{key}/review'
    assert client.post(url, json=payload).json['counts']['boxes'] == 1
    assert client.post(url, json=payload).status_code == 409
    assert client.get('/dataset/item').json['item'] is None
    assert client.get('/dataset/yolo.zip').status_code == 400
    other = store.add('B', 'val', 20, frame(None), (320, 240), [], 'scan')
    store.review(other, 0, 'background', [])
    with client.get('/dataset/yolo.zip') as response:
        assert response.status_code == 200
        with ZipFile(io.BytesIO(response.data)) as z:
            assert z.testzip() is None


def test_photo_trial_uses_original_and_cannot_change_labels_or_live_tracks(tmp_path):
    store = PaperDataset(tmp_path)
    recorder = Recorder(store)
    key = store.add('A', 'val', 11, frame(), (320, 240), [], 'scan')
    assert store.review(key, 0, 'accept', [[100, 171, 115, 182]])
    original = store.item('approved', 0)
    detector = PaperOnlyDetector.__new__(PaperOnlyDetector)
    detector.model_info = {'sha256': 'abc'}
    detector.width, detector.height = 320, 240
    detector._predict = lambda blob: np.array([[[30], [40], [20], [10], [.72]]], dtype=np.float32)
    pipe = Pipeline(detector, 'unused', recorder)
    app = Flask(__name__)
    register_dataset(app, recorder, pipe.wake_camera, detector.predict_photo)
    client = app.test_client()
    url = f'/dataset/{key}/predict'
    assert client.post(url, json={}, headers={'Origin': 'http://untrusted.test'}).status_code == 403
    assert client.post('/dataset/999/predict', json={}).status_code == 404
    result = client.post(url, json={}).json
    assert result['model'] == detector.model_info
    assert result['detections'][0]['xyxy'] == [20, 35, 40, 45]
    assert store.item('approved', 0) == original
    assert not pipe.subscribed() and pipe.result is None


def test_recorder_snapshots_boxes_and_accelerates_on_flight(tmp_path):
    recorder = Recorder(PaperDataset(tmp_path))
    recorder.start('train')
    at = recorder.start_at + .001
    track = SimpleNamespace(box=[10, 20, 19, 30], source='yolo', moving=lambda: False)
    recorder.offer(at-1, 9, frame(), [], [], 240)
    assert recorder.frames.empty()
    recorder.offer(at, 10, frame(), [track], [], 240)
    track.box[0] = 12
    recorder.offer(at+.3, 11, frame(), [track], [], 240)
    assert recorder.frames.qsize() == 1
    assert recorder.frames.get_nowait()[-1] == [((10, 20, 19, 30), 'yolo')]
    recorder.offer(at+.05, 12, frame(), [], [], 240)
    assert recorder.frames.empty()
    recorder.offer(at+.06, 13, frame(), [], [[102, 99, 112, 110]], 240)
    assert recorder.frames.get_nowait()[-1] == [((102, 99, 112, 110), 'motion')]
    recorder.end_at = at-1
    recorder.offer(at+1, 14, frame(), [], [], 240)
    assert not recorder.active and recorder.frames.empty()
