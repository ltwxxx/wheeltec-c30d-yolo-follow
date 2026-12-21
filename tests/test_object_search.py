from types import SimpleNamespace
import math

import numpy as np
import pytest

from follow_control import Sensors, LidarFrame
from object_search import ObjectSearch, boxes_from_model, target_range
from room_grid import Coverage, RoomGrid
from search_patrol import Patrol, terminal_clearance

BOX = [250, 250, 750, 750]
OTHER = [10, 10, 190, 190]


def evidence(t, mm=1000):
    depth = np.full((120, 160), 2200, np.uint16)
    depth[30:90, 40:120] = mm
    clusters = [dict(u=0.5, v=0.5, distance_m=mm / 1000, count=12, u_min=0.4, u_max=0.6, spread_m=0.02)]
    return Sensors(
        depth, 0.9, 0.5, 12.0, LidarFrame(t, np.array([[0.5, 0.5, mm / 1000]]), 1.0, 1.0, clusters)
    )


def observe(s, t, boxes, sensors=None):
    s.issue(dict(captured_at=t, observation_id=str(t), jpeg=str(t)), sensors)
    s.apply(str(t), boxes, t + 0.4, True)


def test_search_pairs_photo_distance_and_two_distinct_frames():
    s = ObjectSearch()
    s.begin('run', '椅子')
    observe(s, 10, [BOX], evidence(10))
    assert s.phase == 'candidate' and s.distance is None
    with pytest.raises(ValueError):
        s.apply('10', [BOX], 10.6, True)
    observe(s, 11, [BOX], evidence(11))
    assert s.phase == 'confirmed' and s.photo == '11' and s.source == 'lidar_depth'
    assert abs(s.distance - 0.9756) < 0.002
    observe(s, 12, [], evidence(12))
    assert s.phase == 'missing' and s.distance is None
    observe(s, 13, [BOX], evidence(13))
    assert s.phase == 'candidate'
    s.expire(17)
    assert s.phase == 'stale' and s.photo is None


def test_ambiguity_selection_refuses_old_choice_or_changed_target():
    s = ObjectSearch()
    s.begin('run', '椅子')
    observe(s, 10, [BOX, OTHER])
    assert s.phase == 'ambiguous' and not s.issue({}, None)
    with pytest.raises(ValueError):
        s.select('old', 0, 11)
    s.select('10', 1, 11)
    observe(s, 12, [BOX, OTHER])
    assert s.phase == 'confirmed' and s.anchor == OTHER
    observe(s, 13, [BOX])
    assert s.phase == 'ambiguous'
    s.begin('new', '纸箱')
    with pytest.raises(ValueError):
        s.apply('13', [BOX], 13.2, True)


def test_semantic_candidate_requires_a_choice_and_fresh_confirming_photo():
    s = ObjectSearch()
    s.begin('run', '黑色凳子')
    def result(t, boxes, name):
        s.issue(dict(captured_at=t, observation_id=str(t), jpeg=str(t)), None)
        s.apply(str(t), boxes, t + 0.4, True, name)

    result(10, [BOX], '黑色办公椅')
    assert s.phase == 'ambiguous' and not s.accepted_interpretation
    assert s.status()['interpretation'] == '黑色办公椅' and s.photos['10'] == '10'
    s.select('10', 0, 10.5)
    assert s.accepted_interpretation == '黑色办公椅'
    with pytest.raises(ValueError):
        result(11, [BOX], '黑色背包')
    result(12, [BOX], '黑色办公椅')
    assert s.phase == 'confirmed'
    result(13, [], '黑色办公椅')
    result(14, [OTHER], '黑色办公椅')
    assert s.phase == 'ambiguous'
    s.begin('new', '水瓶')
    assert not s.interpretation and not s.accepted_interpretation


@pytest.mark.parametrize(
    'boxes', [[[0, 0, 1001, 20]], [[0, 0, 0, 0]], [[True, 1, 5, 10]], 'boxes', None, [BOX] * 9]
)
def test_invalid_model_payload(boxes):
    with pytest.raises(ValueError):
        boxes_from_model(boxes)


def test_same_frame_measurement_disagreement_or_uniform_wall_is_unknown():
    s = evidence(9)
    s.lidar.clusters[0]['distance_m'] = 3
    assert target_range(s, BOX) == (None, None)
    assert target_range(Sensors(np.ones((120, 160)) * 2800, 0.9, 0.5, 5.0), BOX) == (None, None)


def test_room_and_forbidden_masks_cover_robot_radius_and_observations():
    cells = np.zeros((100, 100), np.int8)
    g = RoomGrid(cells, 0.05, [0.0, 0.0, 0.0])
    room = [[0, 0], [1, 0], [1, 1], [0, 1]]
    forbidden = [[[0.4, 0.4], [0.6, 0.4], [0.6, 0.6], [0.4, 0.6]]]
    g = g.restrict(room, forbidden)
    assert not g.safe((50, 50)) and not g.safe((38, 50)) and g.safe((30, 50))
    assert not g.sees((30, 50), (80, 50))
    c = Coverage(g)
    c.record((*g.world((20, 20)), 0.0))
    assert c.seen and c.next((1.0, 1.0, 0.0)) in c.pending
    c.blocked = set(c.pending)
    assert c.next((1.0, 1.0, 0.0)) is None and c.report()['unreachable']


def test_patrol_proximity_does_not_exempt_sibling_obstacles():
    sensors = evidence(10, 400)
    sectors = {side: dict(covered_bins=18, clearance_m=0.5) for side in ('front', 'right', 'left', 'rear')}
    f = dict(sectors=sectors, captured_at=10, scan_at=10)
    d = 0.4 - 0.0244
    assert terminal_clearance(f, sensors, BOX, d, 0.035, 10.05)
    sectors['left']['clearance_m'] = .09
    assert terminal_clearance(f, sensors, BOX, d, 0.035, 10.05)
    sectors['left']['clearance_m'] = .05
    assert not terminal_clearance(f, sensors, BOX, d, 0.035, 10.05)
    sectors['left']['clearance_m'] = .5
    sensors.lidar.points[0] = [0.74, 0.15, 0.3]
    assert not terminal_clearance(f, sensors, BOX, d, 0.035, 10.05)


def test_patrol_waits_for_lidar_to_clear_and_stops_on_sensor_or_localization_loss():
    grid = RoomGrid(np.zeros((100, 100)), 0.05, [0, 0, 0])
    nav = SimpleNamespace(activate=lambda _: None, pose=(2.0, 2.0, 0), pose_at=10)
    p = Patrol(grid, 'run', nav)
    p.stage, p.heading = 'turn', math.pi / 2
    f = dict(
        scan_at=10,
        captured_at=10,
        sectors={s: dict(covered_bins=18, clearance_m=1) for s in ('front', 'left', 'right', 'rear')},
    )
    h = dict(ready=True, available_forward_mps=0.04, odometry=dict(age_s=0.02, forward_mps=0, turn_rad_s=0))
    assert p.velocity(10, ObjectSearch(), f, None, h) == (0.0, 0.1)
    f['sectors']['rear']['clearance_m'] = .05
    assert p.velocity(10.02, ObjectSearch(), f, None, h) == (0.0, 0.0)
    assert 'rear' in p.reason
    f['sectors']['rear']['clearance_m'] = 1.
    assert p.velocity(10.10, ObjectSearch(), f, None, h) == (0.0, 0.0)
    nav.pose_at = f['scan_at'] = f['captured_at'] = 10.53
    assert p.velocity(10.53, ObjectSearch(), f, None, h) == (0.0, 0.1)
    assert p.velocity(10.54, ObjectSearch(), f, None, h, '视觉服务异常') == (0.0, 0.0)
    assert p.velocity(10.82, ObjectSearch(), f, None, h) == (0.0, 0.0)
    assert '雷达观测过期' in p.reason
    nav.pose = None
    assert p.velocity(10.83, ObjectSearch(), f, None, h) == (0.0, 0.0)


def test_patrol_navigation_uses_live_speed_and_body_clearance():
    grid = RoomGrid(np.zeros((100, 100)), 0.05, [0, 0, 0])
    nav = SimpleNamespace(activate=lambda _: None, pose=(2., 2., 0.), pose_at=10.)
    patrol = Patrol(grid, 'run', nav)
    sectors = {s: dict(covered_bins=18, clearance_m=.08) for s in ('front', 'left', 'right', 'rear')}
    frame = dict(scan_at=10., captured_at=10., sectors=sectors)
    def drive(speed):
        return patrol.drive(.04, 0., frame, nav.pose, 10.15, speed)
    assert drive(0.) == (.04, 0.)
    sectors['right']['clearance_m'] = .06
    assert 0 < drive(0.)[0] < .04
    assert drive(.04) == (0., 0.)
    sectors['right']['clearance_m'] = .05
    assert drive(0.) == (0., 0.)


def test_last_step_cancels_immediately_when_target_changes():
    grid = RoomGrid(np.zeros((100, 100)), 0.05, [0, 0, 0])
    nav = SimpleNamespace(activate=lambda _: None, pose=(2, 2, 0), pose_at=10)
    p = Patrol(grid, 'run', nav)
    p.stage, p.final_until, p.final_box, p.final_dist = 'approach', 10.4, BOX, 0.4
    search = SimpleNamespace(phase='confirmed', anchor=OTHER, distance=0.4)
    frame = dict(scan_at=10, captured_at=10,
                 sectors={s: dict(covered_bins=18, clearance_m=1) for s in ('front', 'left', 'right', 'rear')})
    health = dict(ready=True, available_forward_mps=0.04, odometry=dict(age_s=0.02))
    assert p.velocity(10.1, search, frame, None, health) == (0.0, 0.0)
    assert p.final_until == 0 and p.wait_since is None


@pytest.mark.parametrize('millimeters,stage', [(1500, 'standoff'), (500, 'approach'), (344, 'done')])
def test_confirmed_distance_selects_standoff_short_step_or_stop(millimeters, stage):
    grid = RoomGrid(np.zeros((100, 100)), 0.05, [0, 0, 0])
    nav = SimpleNamespace(activate=lambda _: None, pose=(2, 2, 0), pose_at=10)
    p = Patrol(grid, 'run', nav)
    p.wait_since = 8.5
    search = ObjectSearch()
    search.begin('run', '纸箱')
    sensors = evidence(10, millimeters)
    observe(search, 9, [BOX], evidence(9, millimeters))
    observe(search, 10, [BOX], sensors)
    frame = dict(scan_at=10, captured_at=10,
                 sectors={s: dict(covered_bins=18, clearance_m=1) for s in ('front', 'left', 'right', 'rear')})
    health = dict(ready=True, available_forward_mps=0.04, odometry=dict(age_s=0.02, forward_mps=0, turn_rad_s=0))
    assert p.velocity(10.05, search, frame, sensors, health) == (0, 0)
    assert p.stage == stage
    if stage == 'standoff':
        assert math.dist(p.goal, p.target_world) == pytest.approx(0.93)
    elif stage == 'approach':
        assert p.velocity(10.10, search, frame, sensors, health) == (0.035, 0)
        nav.pose = (2.021, 2, 0)
        assert p.velocity(10.15, search, frame, sensors, health) == (0, 0)
    else:
        assert p.final_until == 0
