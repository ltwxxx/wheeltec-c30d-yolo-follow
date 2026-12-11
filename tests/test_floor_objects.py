from types import SimpleNamespace

import numpy as np
from PIL import Image
import pytest

from edge_detector import Detector, FloorObjectDetector
from follow_settings import SETTINGS


def detector_with_output(kind, rows):
    detector = kind.__new__(kind)
    detector.width = detector.height = 640
    detector.input = 'images'
    detector.session = SimpleNamespace(run=lambda *args: [rows.T[None]])
    return detector


def test_floor_boxes_use_class_aware_nms_and_original_camera_coordinates():
    rows = np.array([
        [320, 320, 80, 40, 0, 0, .90, 0, 0],
        [321, 321, 80, 40, 0, 0, .80, 0, 0],
        [320, 320, 80, 40, .75, 0, 0, 0, 0],
        [200, 280, 40, 20, 0, 0, 0, 0, .24],
    ], dtype=np.float32)
    detector = detector_with_output(FloorObjectDetector, rows)
    image = Image.new('RGB', (320, 240))
    boxes = detector.detect(image)
    assert [box['label'] for box in boxes] == ['Paper', 'Bottle']
    assert boxes[0]['xyxy'] == pytest.approx([140, 110, 180, 130])
    person = detector_with_output(Detector, rows)
    person.cfg = SETTINGS
    with pytest.raises(ValueError, match='84'):
        person.detect(image)


def test_person_tracker_still_filters_nonperson_coco_classes():
    rows = np.zeros((2, 84), dtype=np.float32)
    rows[:, :4] = (320, 320, 80, 40)
    rows[:, 4] = (.7, .8)
    rows[1, 5] = .99
    person = detector_with_output(Detector, rows)
    person.cfg = SETTINGS
    result = person.detect(Image.new('RGB', (320, 240)))
    assert len(result) == 1
    assert result[0]['confidence'] == pytest.approx(.7)


def test_score_for_existing_paper_track_does_not_make_another_class_paper():
    rows = np.array([[320, 320, 30, 30, 0, 0, .18, 0, 0],
                     [260, 320, 30, 30, .88, 0, .45, 0, 0]], dtype=np.float32)
    detector = detector_with_output(FloorObjectDetector, rows)
    image = Image.new('RGB', (320, 240))
    assert [b['confidence'] for b in detector.paper_candidates(image)] == pytest.approx([.18])
    assert [b['label'] for b in detector.detect(image)] == ['Bottle']
