import io
import time
from types import SimpleNamespace

import numpy as np
import pytest
from PIL import Image, ImageDraw

from paper_motion import PaperMotion
from paper_stream import CudaPaperDetector, PaperOnlyDetector, Pipeline, Result, read_camera_frame
from paper_tracking import PaperSearch, PaperTracker


def box(x, y=60, score=.8):
    return {'xyxy': [x-5, y-4, x+5, y+4], 'confidence': score}


def test_paper_only_uses_class_zero_and_filters_weak_predictions_on_full_image():
    detector = PaperOnlyDetector.__new__(PaperOnlyDetector)
    detector.width, detector.height = 512, 384
    detector._predict = lambda blob: np.array([[
        [256, 128], [192, 96], [64, 32], [32, 16], [.8, .44]
    ]], dtype=np.float32)
    candidate, = detector.paper_candidates(Image.new('RGB', (320, 240)))
    assert candidate['xyxy'] == pytest.approx([140, 110, 180, 130])
    assert candidate['confidence'] == pytest.approx(.8)
    assert detector.names == ('Paper',)
    assert CudaPaperDetector.names.index('Paper') == 2
    detector._predict = lambda blob: np.zeros((1, 9, 1), dtype=np.float32)
    with pytest.raises(ValueError, match='Expected'):
        detector.paper_candidates(Image.new('RGB', (320, 240)))


@pytest.mark.parametrize('policy,expected', [(None, 2), ('v2', 2), ('v1', 1)])
def test_only_opted_in_paper_models_remove_a_smaller_duplicate(monkeypatch, policy, expected):
    def setup(detector, model):
        tags = {} if policy is None else {'wheeltec.paper_fragments': policy}
        detector.session = SimpleNamespace(get_modelmeta=lambda: SimpleNamespace(custom_metadata_map=tags))
        detector.model_info = {}
        detector.width, detector.height = 512, 384
        detector._predict = lambda blob: np.array([[
            [224, 218], [106, 133], [30, 56], [40, 82], [.57, .78]
        ]], dtype=np.float32)

    monkeypatch.setattr(CudaPaperDetector, '__init__', setup)
    detector = PaperOnlyDetector('local.onnx')
    boxes = detector.paper_candidates(Image.new('RGB', (512, 384)))
    assert len(boxes) == expected
    assert boxes[0]['confidence'] == pytest.approx(.78)
    assert detector.model_info.get('paper_fragments') == ('v1' if expected == 1 else None)


@pytest.mark.parametrize('other,score', [
    ([85, 40, 115, 70], .5),    # A smaller ball at the edge of the larger one.
    ([20, 20, 85, 85], .5),     # Comparable areas.
    ([35, 35, 65, 65], .76),    # Close confidence scores.
    ([100, 40, 130, 70], .5),   # Touching edges.
])
def test_fragment_filter_keeps_distinct_or_ambiguous_balls(other, score):
    parent = {'xyxy': [0, 0, 100, 100], 'confidence': .8}
    assert not PaperOnlyDetector._is_fragment({'xyxy': other, 'confidence': score}, parent)


def test_model_identity_stays_visible_when_waiting_for_camera():
    detector = PaperOnlyDetector.__new__(PaperOnlyDetector)
    detector.model_info = {'paper_only': True, 'threshold': .45, 'class_id': 0}
    pipe = Pipeline(detector, '')
    pipe.reset('相机未连接')
    status = pipe.status()
    assert not status['online'] and not status['tracks']
    assert status['model'] == detector.model_info


def test_fast_crossing_and_one_missing_frame_keep_paper_identity():
    tracker = PaperTracker()
    size = (320, 240)
    assert tracker.update([box(20, score=.18)], size, 1) == []
    target, = tracker.update([box(20)], size, 2)
    tracker.update([box(38, score=.16)], size, 2.02)
    assert tracker.update([], size, 2.04) == []
    recovered, = tracker.update([box(74, score=.16)], size, 2.06)
    assert recovered.identifier == target.identifier
    assert [x for _, x, _ in recovered.points] == [20, 38, 74]
    assert tracker.update([box(180, score=.16)], size, 2.3) == []


def test_two_targets_cross_and_camera_restart_invalidates_old_tracks():
    tracker = PaperTracker()
    size = (320, 240)
    first, second = tracker.update([box(30), box(100)], size, 3)
    tracker.update([box(49), box(81)], size, 3.02)
    tracker.update([box(63), box(68)], size, 3.04)
    assert first.points[-1][1] == 68
    assert second.points[-1][1] == 63
    restarted, = tracker.update([box(68)], size, 1)
    assert restarted.identifier > max(first.identifier, second.identifier)


def part(seq=90, stamp=500, n=3, data=b'jpg'):
    headers = (f'--color\r\nContent-Type: image/jpeg\r\nContent-Length: {n}\r\n'
               f'X-Sequence: {seq}\r\nX-Stamp-Ns: {stamp}\r\n\r\n')
    return headers.encode() + data + b'\r\n'


def test_multipart_preserves_frame_identity_and_rejects_partial_or_oversize_parts():
    stream = io.BytesIO(part() + part(91, 550, 2, b'ab'))
    assert read_camera_frame(stream) == (90, 500, b'jpg')
    assert read_camera_frame(stream) == (91, 550, b'ab')
    for invalid in [part(n=10), part(n=3000000), part(stamp=0), part()[:-2]]:
        with pytest.raises(ValueError):
            read_camera_frame(io.BytesIO(invalid))


def test_camera_loss_and_stale_result_clear_ui_and_do_not_reuse_trajectory():
    pipe = Pipeline(None, 'http://127.0.0.1:8769/camera/color.mjpg')
    now = time.monotonic()
    pipe.result = Result(5, 123, now-.8, b'jpeg', [{'id': 1}])
    assert not pipe.status()['online'] and not pipe.status()['tracks']
    assert b'X-Sequence: 0\r\n' in next(pipe.stream())
    pipe.frame = (0, 5, 123, now, b'pending')
    pipe.reset('已断开')
    assert pipe.epoch == 1 and pipe.result is None and pipe.frame is None
    assert pipe.status()['error'] == '已断开'


def test_observed_motion_keeps_one_id_until_yolo_recognizes_the_landed_ball():
    motion = PaperMotion()
    tracker = PaperTracker()
    background = Image.new('RGB', (320, 240), '#28456b')
    assert motion.candidates(background, 5) == []
    airborne = []
    for frame in range(1, 9):
        image = background.copy()
        x = 50 + frame * 5
        y = 70 + frame
        ImageDraw.Draw(image).ellipse((x - 7, y - 6, x + 7, y + 6), fill='white')
        at = 5 + frame / 60
        observed = tracker.update([], image.size, at, motion.candidates(image, at))
        if observed:
            track, = observed
            assert track.source == 'motion' and track.confidence is None
            airborne.append(track.identifier)
    assert len(airborne) >= 5 and len(set(airborne)) == 1
    confirmed, = tracker.update([box(x + 3, y + 1)], image.size, at + 1 / 60)
    assert confirmed.identifier == airborne[0] and confirmed.source == 'yolo'
    assert tracker.update([], image.size, at + 2 / 60) == []


def test_static_objects_and_large_camera_changes_have_no_motion_candidates():
    motion = PaperMotion()
    first = Image.new('RGB', (320, 240), 'black')
    second = Image.new('RGB', (320, 240), 'white')
    assert motion.candidates(first, 1.) == []
    assert motion.candidates(first, 1.02) == []
    assert motion.candidates(second, 1.04) == []
    assert motion.candidates(second, 1.06) == []


def test_yolo_at_landing_prefers_flight_history_over_one_frame_reflection():
    tracker = PaperTracker()
    for frame, y in enumerate([40, 45, 51, 58]):
        moving = [box(100, y)['xyxy']]
        if frame == 3:
            moving.append(box(101, 70)['xyxy'])
        result = tracker.update([], (320, 240), 2 + frame / 60, moving)
    flight, = result
    weak, = tracker.update([box(100, 60, .18)], (320, 240), 2 + 4 / 60)
    assert weak.identifier == flight.identifier and weak.source == 'motion'
    confirmed, = tracker.update([box(100, 60, .71)], (320, 240), 2 + 5 / 60)
    assert confirmed.identifier == flight.identifier and confirmed.source == 'yolo'


@pytest.mark.parametrize('xs,half_size', [
    ([100, 100, 121], 6),   # Jump from a stationary bright spot.
    ([100, 121, 121], 6),   # Same jump followed by a stationary frame.
    ([100, 104, 108], 6),   # Slow motion at 640 x 480.
    ([100, 110, 120], 3),   # Small reflection.
])
def test_unconfirmed_glints_stay_hidden_until_a_detector_hit(xs, half_size):
    tracker = PaperTracker()
    for i, x in enumerate(xs):
        patch = [x - half_size, 60 - half_size, x + half_size, 60 + half_size]
        assert not tracker.update([], (640, 480), 1 + i / 30, [patch])
    target, = tracker.update([box(xs[-1])], (640, 480), 1 + 3 / 30)
    assert target.source == 'yolo' and target.identifier == 1


@pytest.mark.parametrize('size,fps,step', [((320, 240), 60, 4), ((640, 480), 30, 9)])
def test_two_consistent_motion_steps_can_still_show_a_flying_candidate(size, fps, step):
    tracker = PaperTracker()
    for frame in range(3):
        x = 80 + frame * step
        visible = tracker.update([], size, 2 + frame / fps, [box(x)['xyxy']])
        if frame < 2:
            assert visible == []
    target, = visible
    assert target.source == 'motion' and not target.recognized
    landed, = tracker.update([box(x)], size, 2 + 3 / fps)
    assert landed.identifier == target.identifier and landed.recognized


def test_confirmed_ball_keeps_motion_support_when_slowing_down():
    tracker = PaperTracker()
    first, = tracker.update([box(100)], (640, 480), 1)
    tracker.update([], (640, 480), 1 + 1 / 30, [box(107)['xyxy']])
    current, = tracker.update([], (640, 480), 1 + 2 / 30, [box(108)['xyxy']])
    assert current.identifier == first.identifier and current.source == 'motion'


def test_zoom_recovers_small_objects_in_camera_coordinates_and_keeps_surveying():
    class Detector:
        def __init__(self):
            self.calls = []

        def paper_candidates(self, image):
            self.calls.append(image.size)
            if image.size == (160, 100):
                return [{'xyxy': [51, 54, 106, 95], 'confidence': .68},
                        {'xyxy': [0, 4, 5, 20], 'confidence': .75}]
            return [{'xyxy': [132, 194, 185, 234], 'confidence': .17}]

    detector = Detector()
    search = PaperSearch(detector)
    image = Image.new('RGB', (320, 240))
    for stamp in (2., 2.02, 2.14):
        detected, = search.detect(image, stamp)
        assert detected == {'xyxy': [131, 194, 186, 235], 'confidence': .68}
    assert detector.calls.count((320, 240)) == 2
    assert detector.calls.count((160, 100)) == 3


def test_snapshot_freezes_the_last_boxed_image_without_pausing_other_viewers():
    pipe = Pipeline(None, '')
    now = time.monotonic()
    pipe.last_boxed = Result(42, 420_000_000, now-.2, b'boxed', [{'id': 1}])
    pipe.result = Result(46, 620_000_000, now, b'live', [])
    pipe.lease = now + 2
    frozen = pipe.snapshot()
    assert frozen.get_data() == b'boxed' and frozen.headers['X-Sequence'] == '42'
    assert pipe.status()['sequence'] == 46 and pipe.lease == now + 2
    pipe.last_boxed = Result(15, 150, now-6, b'old', [{'id': 2}])
    assert pipe.snapshot().get_data() == b'live'
    pipe.reset('断线')
    assert pipe.last_boxed is None and pipe.snapshot()[1] == 503


def test_preview_keeps_an_actual_boxed_frame_through_one_miss_and_expires_it():
    pipe = Pipeline(None, '')
    now = time.monotonic()
    pipe.last_boxed = Result(12, 120_000_000, now-.02, b'old with box', [{'id': 4}])
    pipe.result = Result(13, 140_000_000, now, b'new without box', [])
    assert pipe.status()['sequence'] == 12
    assert b'old with box' in next(pipe.stream())
    pipe.result = Result(18, 210_000_000, now, b'new without box', [])
    assert pipe.status()['sequence'] == 18 and pipe.status()['tracks'] == []
