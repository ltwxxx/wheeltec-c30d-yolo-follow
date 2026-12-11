import math
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'sim'))
from follow_helpers import clamp_car, clamp_person, find_person


def orange_image(count, x):
    image = np.zeros((240, 320, 3), dtype=np.uint8)
    image[:count, x, 0] = 160
    image[:count, x, 1] = 100
    return image


def test_find_person_keeps_threshold_and_bearing_direction():
    assert find_person(orange_image(19, 220)) == (None, 19)
    right, count = find_person(orange_image(20, 220))
    left, _ = find_person(orange_image(20, 100))
    assert count == 20
    assert right < 0 < left


def test_clamp_person_keeps_target_grounded_upright_and_still():
    data = type('Data', (), {'qpos': np.zeros(12), 'qvel': np.ones(10)})()

    clamp_person(data, 1, 2)

    assert data.qpos[3] == 0.61
    assert np.array_equal(data.qpos[4:8], (1., 0., 0., 0.))
    assert np.array_equal(data.qvel[2:8], np.zeros(6))


def test_clamp_car_preserves_yaw_and_yaw_rate():
    yaw = math.pi / 3
    data = type('Data', (), {'qpos': np.array([1., 2., 4., math.cos(yaw / 2), 0., 0., math.sin(yaw / 2)]),
                             'qvel': np.ones(6)})()

    clamp_car(data, 0, 0)

    assert np.allclose(data.qpos[:3], (1., 2., 0.09))
    assert np.allclose(data.qpos[3:7], (math.cos(yaw / 2), 0., 0., math.sin(yaw / 2)))
    assert np.array_equal(data.qvel, (1., 1., 0., 0., 0., 1.))
