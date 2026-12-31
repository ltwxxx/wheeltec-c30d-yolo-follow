from dataclasses import replace
import json
import sys
import types
from pathlib import Path
import numpy as np
import pytest
from PIL import Image

from follow_control import Observation, Sensors, LidarFrame, observe_person
from follow_settings import Settings, load_settings
from follow_session import FollowSession
from follow_motion import FollowMotion
from battery_state import BatteryState
from edge_tracking import EdgeTracker
from lidar_geometry import summarize_points

CFG = Settings(camera_to_front_m=.0244, geometry_verified=True, braking_verified=True)
HEALTH = dict(ready=True, available_forward_mps=.25, battery={'latched': False})


def scene(now, distance=1., front=2.):
    sensors = Sensors(None, .89, .5, None, LidarFrame(now, np.empty((0, 3)), front, front))
    obs = Observation(0., 0., None, .15, .5, distance + CFG.camera_to_front_m, .8)
    return {1: obs}, sensors


def tick(session, now, distance=1., front=2., people=None, health=HEALTH):
    obs, sensors = scene(now, distance, front)
    session.update(obs if people is None else people, sensors, now, now, health)
    session.sent(session.data['forward_mps'], session.data['turn_rad_s'])
    return session.data


def running(mode='auto'):
    session = FollowSession(CFG)
    session.start(mode, 1.)
    for now in (1., 1.1, 1.2, 1.3):
        tick(session, now)
    assert session.data['forward_mps'] > 0
    return session


def test_autonomous_session_for_five_minutes_and_restart_idle():
    session = running()
    identifier = session.data['session_id']
    for now in np.arange(1.4, 301.5, .1):
        tick(session, float(now))
    assert session.armed and session.data['session_id'] == identifier
    assert session.data['forward_mps'] == .25
    assert not FollowSession(CFG).armed


def test_missing_locked_person_preserves_identity_and_requires_new_frames():
    session = running()
    tick(session, 1.4, people={})
    assert session.armed and session.data['target'] == 1 and session.data['forward_mps'] == 0
    other = {2: scene(1.5)[0][1]}
    for now in (1.5, 1.6, 1.7, 2.):
        tick(session, now, people=other)
    assert session.data['target'] == 1 and session.data['forward_mps'] == 0
    tick(session, 2.1)
    assert session.data['state'] == 'confirming'
    tick(session, 2.1)
    assert session.data['forward_mps'] == 0
    tick(session, 2.2)
    assert session.data['forward_mps'] > 0


def test_unlocked_grace_then_confirmed_switch():
    session = running('unlocked')
    other = {2: scene(1.4)[0][1]}
    tick(session, 1.4, people=other)
    tick(session, 1.8, people=other)
    assert session.data['target'] == 1 and session.data['forward_mps'] == 0
    tick(session, 2.0, people=other)
    assert session.data['state'] == 'confirming'
    tick(session, 2.1, people=other)
    assert session.data['target'] == 2


def test_arrival_hysteresis_and_near_approach():
    session = running()
    for now, distance in ((1.4, .6), (1.5, .5), (1.6, .4), (1.7, .32), (1.8, .30)):
        tick(session, now, distance)
        if distance < .6:
            assert session.data['forward_mps'] <= .05
    assert session.data['state'] == 'arrived'
    for now in (1.9, 2., 2.1):
        tick(session, now, .39)
        assert session.data['forward_mps'] == 0
    tick(session, 2.2, .41)
    assert session.data['forward_mps'] > 0


def test_corridor_waits_half_second_and_emergency_point_immediate():
    session = running()
    tick(session, 1.4, front=.25)
    assert session.data['state'] == 'waiting_corridor'
    for now in (1.5, 1.6, 1.7, 1.8, 1.9):
        tick(session, now)
        assert session.data['forward_mps'] == 0
    tick(session, 2.01)
    assert session.data['forward_mps'] > 0
    obs, sensors = scene(2.1)
    sensors = replace(sensors, lidar=replace(sensors.lidar, nearest_m=.10))
    session.update(obs, sensors, 2.1, 2.1, HEALTH)
    assert session.data['forward_mps'] == session.data['turn_rad_s'] == 0


def test_stale_frame_scan_and_battery_fault_stop():
    session = running()
    obs, sensors = scene(1.4)
    session.update(obs, sensors, 1.4, 2., HEALTH)
    assert session.data['state'] == 'fault_paused' and session.armed
    session.update(obs, sensors, 2.1, 2.1, HEALTH)
    session.update(obs, sensors, 2.2, 2.2, HEALTH)
    assert session.data['forward_mps'] == 0
    tick(session, 2.3, health=dict(HEALTH, battery={'latched': True}))
    tick(session, 9.)
    assert session.data['state'] == 'fault_paused' and session.data['forward_mps'] == 0


def test_braking_uses_measured_speed_even_after_requested_speed_decreases():
    session = running()
    session.sent(0., 0.)
    health = dict(HEALTH, odometry={'age_s': .1, 'forward_mps': .25, 'turn_rad_s': 0.})
    tick(session, 1.4, distance=.42, health=health)
    tick(session, 1.5, distance=.42, health=health)
    assert session.data['state'] == 'arrived' and session.data['forward_mps'] == 0


def test_visual_fallback_never_fast_or_close():
    planner = FollowMotion(CFG)
    obs, sensors = scene(1.)
    person = replace(obs[1], lidar_distance_m=None)
    assert planner.plan(person, sensors, 1., 1., 0., .25).forward_mps <= .10
    person = replace(person, height_ratio=.95)
    assert planner.plan(person, sensors, 1., 1., 0., .25).forward_mps == 0


def test_unverified_braking_caps_all_follow_modes():
    settings = replace(CFG, braking_verified=False, unlocked_cruise_mps=.25)
    for mode, expected in (("unlocked", .07), ("auto", .07), (1, .07)):
        session = FollowSession(settings)
        session.start(mode, 1.)
        for now in np.arange(1., 2.5, .1):
            tick(session, float(now), distance=1.8)
        assert session.data["forward_mps"] == expected


def test_unlocked_cruise_slows_for_clearance_turns_and_uncertain_range():
    planner = FollowMotion(replace(CFG, braking_verified=True, unlocked_cruise_mps=.25))
    obs, sensors = scene(1., distance=1.8, front=1.8)
    target = obs[1]
    planner.plan(target, sensors, 1., 1., 0., .25, unlocked=True)
    _, sensors = scene(1.1, distance=1.8, front=1.8)
    assert planner.plan(target, sensors, 1.1, 1.1, 0., .25, unlocked=True).forward_mps == .25
    assert planner.plan(target, sensors, 1.1, 1.1, 0., .1, unlocked=True).forward_mps == .1
    assert planner.plan(replace(target, angle_rad=.14), sensors, 1.1, 1.1, 0., .25,
                        unlocked=True).forward_mps <= .1
    sensors = replace(sensors, lidar=replace(sensors.lidar, nearest_m=1.125))
    assert planner.plan(target, sensors, 1.1, 1.1, 0., .25, unlocked=True).forward_mps == pytest.approx(.175)
    sensors = replace(sensors, lidar=replace(sensors.lidar, nearest_m=None))
    assert planner.plan(target, sensors, 1.1, 1.1, 0., .25, unlocked=True).forward_mps <= .1
    _, sensors = scene(1.2, distance=1.8, front=1.8)
    ambiguous = replace(target, lidar_distance_m=None, lidar_candidates_m=(target.lidar_distance_m,))
    assert planner.plan(ambiguous, sensors, 1.2, 1.2, 0., .25, unlocked=True).forward_mps <= .1
    _, sensors = scene(1.3, distance=1.8, front=.25)
    stopped = planner.plan(target, sensors, 1.3, 1.3, .25, .25, unlocked=True)
    assert stopped.state == "waiting_corridor" and stopped.forward_mps == 0


def test_persistent_single_beam_obstacle_is_confirmed():
    planner = FollowMotion(CFG)
    obs, sensors = scene(1.)
    sensors = replace(sensors, lidar=replace(sensors.lidar, nearest_m=.2, front_m=None))
    assert planner.plan(obs[1], sensors, 1., 1., .1, .25).state != 'waiting_corridor'
    assert planner.plan(obs[1], sensors, 1., 1.2, .1, .25).state != 'waiting_corridor'
    sensors = replace(sensors, lidar=replace(sensors.lidar, at=1.2))
    assert planner.plan(obs[1], sensors, 1.2, 1.2, .1, .25).state == 'waiting_corridor'


def test_range_continuity_keeps_target_when_background_cluster_appears():
    planner = FollowMotion(CFG)
    obs, sensors = scene(1., 2.5, 3.)
    planner.plan(obs[1], sensors, 1., 1., 0., .25)
    _, sensors = scene(1.1, 2.5, 3.)
    assert planner.plan(obs[1], sensors, 1.1, 1.1, 0., .25).source == 'lidar'
    ambiguous = replace(obs[1], lidar_distance_m=None, lidar_candidates_m=(5.2, 2.5244))
    _, sensors = scene(1.2, 2.5, 3.)
    plan = planner.plan(ambiguous, sensors, 1.2, 1.2, 0., .25)
    assert plan.source == 'lidar' and plan.distance_m == pytest.approx(2.5)
    _, sensors = scene(2., 2.5, 3.)
    assert planner.plan(ambiguous, sensors, 2., 2., 0., .25).source == 'visual'


def test_battery_latch_recovery_and_data_gaps():
    battery = BatteryState(CFG)
    for now in np.arange(0., 3.2, .1):
        battery.observe(10.4, float(now))
    assert battery.status(3.2)['latched']
    for now in np.arange(3.2, 9.5, .1):
        battery.observe(11.2, float(now))
    assert battery.status(9.5)['latched'] and battery.status(9.5)['recoverable']
    assert battery.arm(9.5) and not battery.latched
    assert battery.status(15.)['limit_mps'] == 0
    gap = BatteryState(CFG)
    gap.observe(10.4, 0.)
    gap.observe(10.4, 10.)
    assert not gap.latched
    gap.latched = True
    gap.observe(11.5, 20.)
    gap.observe(11.5, 30.)
    assert not gap.arm(30.)


def test_configuration_rejects_invalid_limits(tmp_path):
    for data in ({'max_speed_mps': .8}, {'battery_stop_s': 1}, {'camera_to_front_m': float('nan')},
                 {'max_speed_mps': None}, {'geometry_verified': 'true'}, {'teleop_low_voltage_protection': 'false'},
                 {'teleop_max_turn_rad_s': 1.01}, {'teleop_max_spin_rad_s': 1.81}, {'teleop_max_spin_rad_s': 0}):
        path = tmp_path / 'cfg.json'
        path.write_text(json.dumps(data))
        with pytest.raises((ValueError, TypeError)):
            load_settings(path)


def test_existing_config_keeps_manual_voltage_protection_by_default(tmp_path):
    path = tmp_path / 'previous-settings.json'
    path.write_text(json.dumps({'max_speed_mps': .25}))
    assert load_settings(path).teleop_low_voltage_protection is True


def test_existing_config_preserves_custom_manual_turn_speed(tmp_path):
    path = tmp_path / 'previous-settings.json'
    path.write_text(json.dumps({'max_turn_rad_s': .17}))
    previous = load_settings(path)
    assert previous.teleop_max_turn_rad_s == previous.teleop_max_spin_rad_s == .17
    path.write_text(json.dumps({'max_turn_rad_s': .17, 'teleop_max_turn_rad_s': .6}))
    current = load_settings(path)
    assert current.max_turn_rad_s == .17 and current.teleop_max_spin_rad_s == .6


def test_front_offset_and_spatial_clusters():
    pts = np.array([[-.04, 0, .4244], [-.02, 0, .4244], [0., 0, .4244],
                    [.02, 0, .4244], [.6, 0, .2]])
    projected, front, nearest, clusters = summarize_points(pts, np.arange(5), .89, .89, .5, .5)
    assert front == pytest.approx(.4) and nearest == pytest.approx(.4)
    assert len(clusters) == 1
    sensors = Sensors(None, .89, .5, None, LidarFrame(1., np.array(projected), front, nearest, tuple(clusters)))
    person = observe_person((.3, .1, .7, .9), sensors, use_depth=False)
    assert person.lidar_distance_m == pytest.approx(.4244)


class NoReid:
    status = {'ready': False}
    def poll(self):
        return None
    def submit(self, *args):
        pass


class FakeDetector:
    def __init__(self):
        self.people = []
    def detect(self, image):
        return self.people


def test_low_confidence_maintains_track_but_does_not_create_one():
    detector = FakeDetector()
    tracker = EdgeTracker(detector, NoReid())
    image = Image.new('RGB', (480, 360), 'blue')
    detector.people = [{'xyxy': [80, 30, 180, 330], 'confidence': .9}]
    assert tracker.track(image, 1.) == {}
    assert 1 in tracker.track(image, 1.1)
    detector.people = [{'xyxy': [85, 30, 185, 330], 'confidence': .2},
                       {'xyxy': [300, 30, 400, 330], 'confidence': .2}]
    assert list(tracker.track(image, 1.2)) == [1]
    detector.people = []
    assert tracker.track(image, 1.3) == {}  # Prediction cannot authorize movement.
    detector.people = [{'xyxy': [90, 30, 190, 330], 'confidence': .9}]
    assert tracker.track(image, 1.4) == {}
    assert 1 in tracker.track(image, 1.5)


def test_locked_crossing_waits_for_identity():
    detector = FakeDetector()
    tracker = EdgeTracker(detector, NoReid())
    image = Image.new('RGB', (480, 360), 'blue')
    detector.people = [{'xyxy': [80, 30, 180, 330], 'confidence': .9}]
    tracker.track(image, 1.)
    tracker.track(image, 1.1)
    detector.people.append({'xyxy': [110, 30, 210, 330], 'confidence': .9})
    assert 1 not in tracker.track(image, 1.2, selected_id=1)


def test_low_confidence_duplicate_torso_does_not_block_selected_person():
    detector = FakeDetector()
    tracker = EdgeTracker(detector, NoReid())
    image = Image.new('RGB', (320, 240), 'blue')
    detector.people = [{'xyxy': [130, 82, 176, 167], 'confidence': .4}]
    tracker.track(image, 1.)
    tracker.track(image, 1.1)
    detector.people.append({'xyxy': [132, 83, 175, 115], 'confidence': .2})
    assert 1 in tracker.track(image, 1.2, selected_id=1)
    detector.people[0]['confidence'] = .25
    assert 1 in tracker.track(image, 1.3, selected_id=1)


@pytest.fixture
def viewer(monkeypatch, tmp_path):
    monkeypatch.setenv('WHEELTEC_EDGE_MODEL', 'test-model')
    module = types.ModuleType('edge_detector')
    module.Detector = FakeDetector
    monkeypatch.setitem(sys.modules, 'edge_detector', module)
    sys.modules.pop('camera_viewer', None)
    import camera_viewer as viewer
    viewer.control_link.update(HEALTH)
    now = viewer.time.monotonic()
    viewer.control_link.update(health_at=now, bridge_time=now)
    viewer.SHUTDOWN_KEY_FILE = tmp_path / 'shutdown.key'
    viewer.SHUTDOWN_KEY_FILE.write_bytes(b'x'*48)
    viewer.actuator_request = lambda *args, **kwargs: {'ok': True, 'arm_id': 'test-arm'}
    return viewer


@pytest.mark.parametrize('hazard', ['person', 'stale', 'inference', 'disabled', 'late_obstacle', 'expired_scan'])
def test_passage_uses_lidar_for_obstacles_and_stops_on_faults(viewer, monkeypatch, hazard):
    viewer.state.update(enabled=True, inference_error=False)
    viewer.observation_time = 10.
    viewer.control_link.update(health_at=10., bridge_time=10.,
                               odometry=dict(age_s=.01, forward_mps=0., pose=[0., 0., 0.]))
    p = viewer.passage
    p.beat('gpu', 10.)
    p.start('通行', True, 10.)
    p.frame = dict(captured_at=10., scan_at=10., sectors={
        s: dict(clearance_m=.09, covered_bins=18) for s in ('front', 'left', 'right', 'rear')})
    p.update_scan(dict(stamp=1, scan_age=.22 if hazard == 'expired_scan' else .01,
                       sectors=p.frame['sectors']), 10.)
    p.action, p.until = 'forward', 10.6
    viewer.plan_tick(10.02)
    assert viewer.pending_command[-2:] == (.04, 0.)
    if hazard == 'person':
        viewer.observations.update(scene(10.)[0])
        assert '画面有人' in viewer.brake_trial_block(10.04, .04)
        viewer.plan_tick(10.04)
        assert p.action == 'forward' and viewer.pending_command[-2:] == (.04, 0.)
        sectors = dict(p.frame['sectors'], front=dict(clearance_m=.05, covered_bins=18))
        p.update_scan(dict(stamp=2, scan_age=0., sectors=sectors), 10.05)
        viewer.plan_tick(10.06)
        assert 'front' in p.reason and viewer.pending_command[-2:] == (0., 0.)
        return
    elif hazard in ('late_obstacle', 'expired_scan'):
        if hazard == 'late_obstacle':
            sectors = dict(p.frame['sectors'], left=dict(clearance_m=.04, covered_bins=18))
            p.update_scan(dict(stamp=2, scan_age=0., sectors=sectors), 10.03)
        sent = []
        monkeypatch.setattr(viewer.time, 'monotonic', lambda: 10.04)
        viewer.actuator_request = lambda method, path, payload: sent.append(payload)
        viewer.send_latest_command()
        assert p.action == 'stop' and not sent[-1]['active']
        assert ('left' if hazard == 'late_obstacle' else '过期') in p.reason
        return
    elif hazard == 'stale':
        viewer.observation_time = 9.
    elif hazard == 'inference':
        viewer.state['inference_error'] = True
    else:
        viewer.state['enabled'] = False
    viewer.plan_tick(10.04)
    assert p.action == 'stop' and viewer.pending_command[-2:] == (0., 0.)
    assert '人' in p.reason


def test_object_snapshot_uses_same_frame_and_leaves_control_idle(viewer):
    import base64
    from io import BytesIO

    output = BytesIO()
    Image.new('RGB', (32, 24)).save(output, 'JPEG')
    photo = base64.b64encode(output.getvalue()).decode()
    viewer.floor_detector = types.SimpleNamespace(detect=lambda im: [
        {'label': 'Paper', 'confidence': .8, 'xyxy': [2, 3, im.width, im.height]}])
    client = viewer.app.test_client()
    assert client.post('/objects/detect').status_code == 503
    viewer.passage.frame = dict(captured_at=viewer.time.monotonic(), observation_id='42', jpeg=photo)
    with viewer.floor_detector_lock:
        assert client.post('/objects/detect').status_code == 429
    data = client.post('/objects/detect').get_json()
    assert (data['observation_id'], data['width'], data['height'], data['jpeg']) == ('42', 32, 24, photo)
    assert data['detections'][0]['xyxy'] == [2, 3, 32, 24]
    viewer.passage.frame['captured_at'] -= 5
    assert client.post('/objects/detect').status_code == 503
    assert viewer.passage.id is None and not viewer.session.armed and viewer.pending_command is None


def test_teleop_stream_legacy_bridge_skips_backlog_and_preserves_capture_timestamp(viewer, monkeypatch):
    bridge = types.SimpleNamespace(request=lambda *a, **kw: None, close=lambda: None,
                                   getresponse=lambda: types.SimpleNamespace(status=404, read=lambda _: b''))
    monkeypatch.setattr(viewer, 'HTTPConnection', lambda *a, **kw: bridge)
    monkeypatch.setattr(viewer, 'time', types.SimpleNamespace(monotonic=lambda: 10.))
    client = viewer.app.test_client()
    first = dict(observation_id='1796807627566233959', captured_at=9.8, jpeg='YWJj')
    viewer.passage.frame = first
    with client.get('/teleop/frames', buffered=False) as response:
        assert response.mimetype == 'text/event-stream'
        assert response.headers['Cache-Control'] == 'no-store'
        chunks = iter(response.response)
        assert next(chunks).startswith(b'retry:')

        def read_event():
            line = next(chunks)
            assert line.startswith(b'data: ') and line.endswith(b'\n\n')
            return json.loads(line[6:])

        assert read_event() == dict(boot=viewer.BOOT_MARKER, id=first['observation_id'],
                                    captured_at=9.8, jpeg='YWJj')
        # Pause the HTTP consumer while the capture slot is replaced twice.
        assert viewer.lock.acquire(blocking=False)
        try:
            viewer.passage.frame = dict(first, observation_id='skipped', captured_at=9.85)
            viewer.passage.frame = dict(first, observation_id='newest', captured_at=9.9, jpeg='ZA==')
        finally:
            viewer.lock.release()
        assert read_event() == dict(boot=viewer.BOOT_MARKER, id='newest', captured_at=9.9, jpeg='ZA==')
        assert list(viewer.teleop.frames) == [(first['observation_id'], 9.8), ('newest', 9.9)]
        viewer.passage.frame = dict(viewer.passage.frame)
        assert next(chunks).startswith(b':')
        viewer.passage.frame = dict(first, observation_id='old', captured_at=9.6)
        assert next(chunks).startswith(b':')
        viewer.passage.frame = None
        assert next(chunks).startswith(b':')
        viewer.passage.frame = dict(first, observation_id='back', captured_at=10.)
        assert read_event()['id'] == 'back'
        assert [fid for fid, _ in viewer.teleop.frames] == [first['observation_id'], 'newest', 'back']


@pytest.mark.parametrize('query', ['', '?fps=30', '?fps=60', '?fps=6000'])
def test_teleop_preview_is_independent_of_slow_fusion_and_needs_display_ack(viewer, monkeypatch, query):
    import teleop

    clock = [10.]
    sleeps = []
    timer = types.SimpleNamespace(monotonic=lambda: clock[0], sleep=sleeps.append)
    monkeypatch.setattr(viewer, 'time', timer)
    monkeypatch.setattr(teleop, 'time', timer)
    requests = []
    stamp = 1796807627566233959
    frames = iter([(200, stamp, .002), (204, 0, 0.), (200, stamp, 0.),
                   (200, stamp + 1, .36), (200, stamp + 2, .025)])

    class Bridge:
        closed = False

        def request(self, method, path, headers):
            assert (method, path) == ('GET', '/teleop-frame')
            assert headers.get('X-Preview-Detail') == ('native' if query in ('?fps=30', '?fps=60') else None)
            requests.append(headers['X-After-Frame'])

        def getresponse(self):
            status, identifier, age = next(frames)
            clock[0] += .01
            body = json.dumps(dict(stamp=identifier, request_age=age, color='YWJj')).encode()
            return types.SimpleNamespace(status=status, read=lambda _: body if status == 200 else b'')

        def close(self):
            self.closed = True

    bridge = Bridge()
    monkeypatch.setattr(viewer, 'HTTPConnection', lambda *a, **kw: bridge)
    viewer.passage.frame = dict(observation_id='fusion', captured_at=9.8, jpeg='ZA==')
    with viewer.app.test_client().get('/teleop/frames' + query, buffered=False) as response:
        stream = iter(response.response)
        assert next(stream).startswith(b'retry:')
        first = json.loads(next(stream)[6:])
        assert first['captured_at'] == pytest.approx(9.998)
        assert first['id'] == str(stamp)
        drive = viewer.teleop
        cmd = dict(token=drive.start(clock[0]), seq=1, forward=1, turn=0, frame=first['id'])
        drive.input(cmd, clock[0])
        for _ in range(3):
            assert next(stream).startswith(b':')  # no new capture, repeated stamp, expired capture
        last = json.loads(next(stream)[6:])
        assert last['id'] == str(stamp + 2)
        assert [x[0] for x in drive.frames] == [first['id'], last['id']]
        assert drive.view_at == first['captured_at']  # offering a frame cannot move the watchdog
        drive.input(dict(cmd, seq=2, frame=last['id']), clock[0])
        assert drive.view_at == last['captured_at']
        assert viewer.passage.frame['observation_id'] == 'fusion'
    assert bridge.closed
    assert requests == ['0', str(stamp), str(stamp), str(stamp), str(stamp + 1)]
    # The bridge takes 10 ms. At full rate, the first image was already 2 ms
    # old at request time. A 204, duplicate or stale frame can retry immediately.
    if query in ('?fps=30', '?fps=60'):
        assert sleeps == pytest.approx([1/30 + .0005 - .002 - .010, 0., 0., 0.])
    else:
        assert sleeps == pytest.approx([.04] * 4)


def test_teleop_fullscreen_is_per_stream_and_does_not_change_detection(viewer, monkeypatch):
    periods = []

    def frames(period):
        periods.append(period)
        yield dict(observation_id=str(len(periods)), captured_at=viewer.time.monotonic(), jpeg='YWJj')

    monkeypatch.setattr(viewer, 'teleop_video_frames', frames)
    client = viewer.app.test_client()
    page = client.get('/teleop').get_data(as_text=True)
    assert 'id="fullscreen"' in page and '/teleop/frames?fps=30' in page
    with client.get('/teleop/frames?fps=30', buffered=False) as full:
        full_events = iter(full.response)
        assert next(full_events).startswith(b'retry:') and next(full_events).startswith(b'data:')
        with client.get('/teleop/frames', buffered=False) as normal:
            assert b'data:' in normal.data
    assert periods == [None, .05]
    assert viewer.EDGE_CAPTURE_PERIOD_S == .05
    assert not viewer.teleop.token and viewer.pending_command is None


def test_teleop_on_demand_preview_preserves_exposure_and_rejects_stale_frames(viewer, monkeypatch):
    import base64
    from io import BytesIO

    image = BytesIO()
    Image.new('RGB', (320, 240), 'navy').save(image, 'JPEG')
    stamp = '1796807627566233959'
    frame = dict(observation_id=stamp, captured_at=12.25, preview=True,
                 jpeg=base64.b64encode(image.getvalue()).decode('ascii'))
    closed = []

    def frames(period):
        try:
            yield frame
            pytest.fail('A snapshot must not wait for further frames')
        finally:
            closed.append(period)

    monkeypatch.setattr(viewer, 'teleop_video_frames', frames)
    monkeypatch.setattr(viewer, 'time', types.SimpleNamespace(monotonic=lambda: 12.3))
    client = viewer.app.test_client()
    page = client.get('/teleop', headers={'X-Wheeltec-Direct': '1'})
    assert b'const pullPreview = true;' in page.data
    assert b'const pullPreview = false;' in client.get('/teleop').data
    uri = '/teleop/frame.jpg?preview=small&boot='
    assert client.get(uri + 'old').status_code == 409 and not closed
    uri += viewer.BOOT_MARKER
    response = client.get(uri)
    assert response.status_code == 200 and response.mimetype == 'image/jpeg'
    assert response.headers['X-Frame-Id'] == stamp
    assert response.headers['X-Stamp-Ns'] == '12250000000'
    assert response.headers['Cache-Control'] == 'no-store'
    assert Image.open(BytesIO(response.data)).size == (224, 168)
    assert list(viewer.teleop.frames) == [(stamp, 12.25)]
    assert client.get(uri + '&after=' + stamp).status_code == 204
    assert client.get(uri.replace('small', 'normal')).data == image.getvalue()
    frame.update(observation_id='stale', captured_at=11.8)
    assert client.get(uri.replace('small', 'native')).status_code == 204
    assert closed == [viewer.EDGE_CAPTURE_PERIOD_S] * 3 + [None]
    assert list(viewer.teleop.frames) == [(stamp, 12.25)]
    assert not viewer.teleop.token and viewer.pending_command is None


def test_legacy_low_bandwidth_receiver_gets_smaller_copy_with_same_id(viewer, monkeypatch):
    import base64
    from io import BytesIO

    source = BytesIO()
    Image.fromarray(np.random.default_rng(12).integers(0, 255, (240, 320), dtype=np.uint8)).save(source, 'JPEG')
    frame = dict(observation_id='rgb-42', captured_at=10., preview=True,
                 jpeg=base64.b64encode(source.getvalue()).decode('ascii'))

    def frames(period):
        yield frame

    monkeypatch.setattr(viewer, 'teleop_video_frames', frames)
    monkeypatch.setattr(viewer, 'time', types.SimpleNamespace(monotonic=lambda: 10.02))
    with viewer.app.test_client().get('/teleop/frames?fps=10', buffered=False) as response:
        chunks = iter(response.response)
        assert next(chunks).startswith(b'retry:')
        packet = json.loads(next(chunks)[6:])
        assert packet['id'] == 'rgb-42' and packet['captured_at'] == 10.
        assert len(packet['jpeg']) < len(frame['jpeg'])
        assert Image.open(BytesIO(base64.b64decode(packet['jpeg']))).size == (224, 168)


def test_manual_http_drive_exclusive_dispatch_stop_and_late_commands(viewer, monkeypatch):
    client = viewer.app.test_client()
    now = viewer.time.monotonic()
    odom = dict(age_s=.02, at=now, pose=[1., 2., 0.], forward_mps=0., turn_rad_s=0.)
    limits = dict(linear_mps=.25, turn_rad_s=1., spin_rad_s=1.8, reason='', low_voltage_protection=False)
    health = dict(HEALTH, ok=True, bridge_time=now, active=False, odometry=odom, manual_limits=limits,
                  available_forward_mps=0., battery={'latched': True, 'recoverable': False, 'voltage': 10.3})
    calls = []
    def bridge(method, path, payload=None):
        calls.append((path, payload))
        return health if path == '/health' else {'arm_id': 'manual-test', 'ok': True}
    monkeypatch.setattr(viewer, 'actuator_request', bridge)
    viewer.passage.frame = dict(captured_at=now, scan_at=0., observation_id='exact-frame', jpeg='YWJj',
                                sectors=None)
    assert client.get('/teleop').status_code == 200 and calls == []
    response = client.get('/teleop/frame.jpg')
    assert response.data == b'abc' and response.headers['X-Frame-Id'] == 'exact-frame'
    assert client.get('/teleop/frame.jpg?after=exact-frame').status_code == 204
    def start():
        return client.post('/teleop/start', json={'start_status': client.get('/teleop/state').json['start_status']})
    token = start().json['token']
    assert client.get('/teleop/state').json['speed_limits'] == limits
    # A new scan sees an obstacle in every direction after manual takeover.
    viewer.passage.frame.update(scan_at=now, sectors={
        side: dict(clearance_m=.01, covered_bins=18) for side in ('front', 'rear', 'left', 'right')
    })
    command = dict(token=token, frame='exact-frame', seq=1, forward=-1, turn=1)
    assert start().status_code == 409
    status = client.get('/status').json
    assert status['teleop']['active'] and token not in json.dumps(status)
    assert client.get('/healthz').json['idle'] is False
    assert client.post('/follow', json=dict(target='auto', seq=1, start_status=status['start_status']),
                       headers={'X-Follow-Page': 'a'*36}).status_code == 409
    assert client.post('/passage/start', json=dict(task='stop', execute=False, start_status=status['start_status'])).status_code == 409
    assert client.post('/room/mapping', json={}).status_code == 409
    for operation in ('start', 'stop'):
        assert client.post(f'/lab/{operation}', json={}).json == {'error': '请先停止当前任务'}
    assert client.post('/teleop/input', json=command).status_code == 200
    viewer.plan_tick(viewer.time.monotonic())
    viewer.send_latest_command()
    assert calls[-1][1]['active'] and calls[-1][1]['forward_mps'] == -.25 and calls[-1][1]['turn_rad_s'] == 1.
    # A key release also invalidates a plan already waiting for dispatch.
    viewer.plan_tick(viewer.time.monotonic())
    assert client.post('/teleop/input', json=dict(command, seq=3, forward=0, turn=0)).status_code == 200
    viewer.send_latest_command()
    assert calls[-1][1]['active'] is False
    assert client.post('/teleop/input', json=dict(command, seq=2)).status_code == 409
    assert client.post('/follow', json={'target': None}).status_code == 200
    assert calls[-1][0] == '/stop' and client.get('/healthz').json['idle']
    assert client.post('/teleop/input', json=dict(command, seq=4)).status_code == 409
    assert client.post('/teleop/start', json=dict(start_status=status['start_status'])).status_code == 409
    assert start().json['token'] != token
    assert client.post('/teleop/end', json={'token': token}).status_code == 409


def test_teleop_rgb_reaches_dispatch_while_fusion_stalls(viewer, monkeypatch):
    import teleop

    client = viewer.app.test_client()
    clock = [viewer.time.monotonic()]
    timer = types.SimpleNamespace(monotonic=lambda: clock[0])
    monkeypatch.setattr(viewer, 'time', timer)
    monkeypatch.setattr(teleop, 'time', timer)
    packet = json.dumps(dict(stamp=4321, request_age=.03, color='YWJj')).encode()
    camera = types.SimpleNamespace(request=lambda *a, **kw: None, close=lambda: None,
                                   getresponse=lambda: types.SimpleNamespace(status=200, read=lambda _: packet))
    monkeypatch.setattr(viewer, 'HTTPConnection', lambda *a, **kw: camera)
    limits = dict(linear_mps=.25, turn_rad_s=1., reason='')
    odom = dict(age_s=.01, at=clock[0], pose=[0., 0., 0.], forward_mps=0., turn_rad_s=0.)
    health = dict(ok=True, ready=True, manual_limits=limits, bridge_time=clock[0], odometry=odom)
    viewer.control_link.update(health, health_at=clock[0])
    commands = []

    def actuator(method, path, payload=None):
        if path == '/health':
            return health
        if path == '/arm':
            return {'arm_id': 'isolated'}
        assert path == '/command'
        commands.append(payload)
        return {'ok': True}

    monkeypatch.setattr(viewer, 'actuator_request', actuator)
    viewer.passage.frame = dict(captured_at=clock[0]-2., observation_id='fusion')
    assert client.get('/teleop/state').json['unavailable'] == '车头画面已过期'
    with client.get('/teleop/frames', buffered=False) as response:
        events = iter(response.response)
        next(events)
        view = json.loads(next(events)[6:])
    state = client.get('/teleop/state').json
    assert state['unavailable'] == ''
    assert state['video'] == dict(source='preview', camera_ms=30., displayed_ms=None, shared_ms=2000.)
    token = client.post('/teleop/start', json={'start_status': state['start_status']}).json['token']
    cmd = dict(token=token, forward=1, turn=0, seq=1, frame=view['id'])
    assert client.post('/teleop/input', json=cmd).status_code == 200
    assert viewer.control_wake.is_set()
    viewer.control_wake.clear()
    viewer.plan_tick(clock[0])
    assert viewer.pending_command[2] == view['captured_at']
    viewer.send_latest_command()
    assert commands[-1]['active'] and commands[-1]['forward_mps'] == .25
    assert viewer.passage.frame['observation_id'] == 'fusion'

    # A renewal is not a second key-down. It must not cause a busy loop.
    assert client.post('/teleop/input', json=dict(cmd, seq=2)).status_code == 200
    assert not viewer.control_wake.is_set()
    viewer.plan_tick(clock[0])
    assert client.post('/teleop/input', json=dict(cmd, seq=3, turn=1)).status_code == 200
    assert viewer.control_wake.is_set() and viewer.pending_command is None
    viewer.plan_tick(clock[0])
    assert client.post('/teleop/input', json=dict(cmd, seq=4, forward=0)).status_code == 200
    assert commands[-1] == {'active': False} and viewer.pending_command is None

    # A missed frame at key-down must latch even if the next renewal beats the control tick.
    assert client.post('/teleop/input', json=dict(cmd, seq=5, frame=None)).status_code == 200
    assert client.post('/teleop/input', json=dict(cmd, seq=6)).status_code == 200
    viewer.plan_tick(clock[0])
    viewer.send_latest_command()
    assert not commands[-1]['active'] and client.get('/teleop/state').json['blocked']

    # A correctly released key can be pressed again. Expire the actual displayed
    # exposure between planning and dispatch while odometry and inputs are fresh.
    assert client.post('/teleop/input', json=dict(cmd, seq=7, forward=0)).status_code == 200
    clock[0] += .30
    viewer.control_link['health_at'] = clock[0]
    assert client.post('/teleop/input', json=dict(cmd, seq=8)).status_code == 200
    viewer.plan_tick(clock[0])
    assert viewer.pending_command[3] == .25
    clock[0] += .03
    viewer.send_latest_command()
    assert not commands[-1]['active']
    assert client.get('/teleop/state').json['unavailable'] == '车头画面已过期'


def test_recording_is_independent_of_drive_and_only_serves_complete_clips(viewer, monkeypatch, tmp_path):
    import threading
    import teleop_recording as video

    recorder = video.CameraRecorder(tmp_path)
    monkeypatch.setattr(viewer, 'recorder', recorder)
    monkeypatch.setattr(video.shutil, 'which', lambda tool: tool)
    monkeypatch.setattr(video.shutil, 'disk_usage', lambda _: types.SimpleNamespace(free=5 * 1024**3))
    written = threading.Event()

    def capture(path):
        path.write_bytes(b'camera clip')
        written.set()
        assert recorder._stop.wait(5)
        return ''

    monkeypatch.setattr(recorder, '_capture', capture)
    monkeypatch.setattr(viewer, 'actuator_request', lambda *a: pytest.fail('recorder touched the chassis'))
    client = viewer.app.test_client()
    start, stop = '/teleop/recording/start', '/teleop/recording/stop'
    clips = '/teleop/recordings'
    assert client.post(start, json={}, headers={'Origin': 'https://outside.invalid'}).status_code == 403
    assert client.post(start, data='').status_code == 400
    result = client.post(start, json={}).json
    assert written.wait(2)
    name = result['id']
    assert client.get('/teleop/state').json['recording']['id'] == name
    assert client.get('/healthz').json['idle']
    assert client.post(start, json={}).status_code == 409
    assert client.post(stop, json={'id': 'previous'}).status_code == 409
    assert client.get(clips).json['clips'] == []
    for file in (name, name + '.part', 'shutdown.key', '../config.py'):
        assert client.get(clips + '/' + file).status_code == 404
    assert client.post(stop, json={'id': name}).status_code == 200
    for _ in range(200):
        if recorder.status()['phase'] == 'idle':
            break
        viewer.time.sleep(.01)
    assert client.get(clips).json['clips'] == [dict(name=name, bytes=11)]
    with client.get(clips + '/' + name) as download:
        assert download.data == b'camera clip'
        assert download.mimetype == 'video/mp4'
        assert 'attachment' in download.headers['Content-Disposition']
    assert client.post(stop, json={'id': name}).status_code == 409
    assert client.get('/healthz').json['idle']
    monkeypatch.setattr(viewer, 'VIEW_ONLY', True)
    assert client.post(start, json={}).status_code == client.get(clips + '/' + name).status_code == 404


def test_manual_start_rejects_latched_battery_without_arming(viewer, monkeypatch):
    now = viewer.time.monotonic()
    calls = []
    def bridge(method, path, payload=None):
        calls.append(path)
        return dict(ok=True, bridge_time=now, available_forward_mps=0.,
                    battery={'latched': True, 'recoverable': False, 'reason': '低电压保护'})
    monkeypatch.setattr(viewer, 'actuator_request', bridge)
    client = viewer.app.test_client()
    mark = client.get('/teleop/state').json['start_status']
    response = client.post('/teleop/start', json={'start_status': mark})
    assert response.status_code == 409 and response.json['error'] == '低电压保护'
    assert calls == ['/health'] and viewer.teleop.token is None


def test_http_search_owns_its_analysis_photo_and_rejects_late_results(viewer, tmp_path):
    import base64
    client = viewer.app.test_client()
    key = 't'*48
    worker = 'w'*32
    viewer.GPU_KEY_FILE = tmp_path / 'gpu.key'
    viewer.GPU_KEY_FILE.write_text(key)
    auth = {'X-GPU-Key': key}
    send = lambda path, payload: client.post(path, json=dict(payload, worker=worker), headers=auth)
    send('/passage/heartbeat', {'supports_search':True})
    mark = client.get('/status').json['start_status']
    assert client.post('/search/start',json={'query':'纸箱','execute':True,'start_status':mark}).status_code==409
    start = client.post('/search/start',json={'query':'纸箱','start_status':mark})
    assert start.status_code==200
    sid=start.json['session_id']
    assert send('/passage/heartbeat', {'supports_search': True}).json['static_search'] is True
    mark=client.get('/status').json['start_status']
    assert client.post('/passage/start',json={'task':'走','execute':False,'start_status':mark}).status_code==409
    viewer.passage.frame=dict(captured_at=viewer.time.monotonic(),scan_at=viewer.time.monotonic(),
                              observation_id='original',jpeg=base64.b64encode(b'original jpeg').decode(),sectors={})
    assert client.get('/passage/observation').json['kind']=='search'
    viewer.passage.frame=dict(viewer.passage.frame,observation_id='later',jpeg='other')
    data=dict(session_id=sid,observation_id='original',boxes=[[100,100,250,250],[500,200,680,500]],inference_ok=True)
    assert send('/passage/matches',data).status_code==200
    url='/search/photo/'+sid+'/original'
    assert client.get(url).data==b'original jpeg'
    assert client.get('/status').json['search']['phase']=='ambiguous'
    assert send('/passage/decision',dict(data,action='forward',seq=1)).status_code==409
    new=client.post('/search/refine',json={'session_id':sid,'query':'左侧纸箱'})
    assert new.status_code==200 and new.json['session_id']!=sid
    changed=client.post('/search/refine',json={'session_id':new.json['session_id'],'query':'帮我找黑色凳子'})
    assert changed.status_code==200 and changed.json['phase']=='waiting'
    assert client.post('/search/refine',json={'session_id':sid,'query':'旧请求'}).status_code==409
    assert send('/passage/matches',data).status_code==409
    assert client.get(url).status_code==404
    assert client.post('/follow',json={'target':None}).status_code==200
    assert client.get('/status').json['search'] is None


def test_supervised_step_expires_and_rejects_model_decisions_and_replays(viewer, monkeypatch):
    now = [100.0]
    monkeypatch.setattr(viewer.time, 'monotonic', lambda: now[0])
    viewer.passage.beat('w'*32, now[0])
    viewer.GPU_KEY_FILE = viewer.SHUTDOWN_KEY_FILE
    viewer.state.update(enabled=True, inference_error=False)
    viewer.observation_time = now[0]
    sectors = {s: {'covered_bins': 18, 'clearance_m': .8} for s in ('front','left','right','rear')}
    viewer.passage.frame = dict(captured_at=100., scan_at=100., sectors=sectors)
    health = dict(HEALTH, ok=True, bridge_time=100., active=False,
                  sent=dict(forward_mps=0.,turn_rad_s=0.),
                  odometry=dict(age_s=.01,forward_mps=0.,turn_rad_s=0.,pose=[0.,0.,0.]))
    viewer.control_link.update(health, health_at=100.)
    viewer.actuator_request = lambda method, path, *a: health if path=='/health' else {'ok':True,'arm_id':'test'}
    mark = [viewer.BOOT_MARKER,100.,viewer.start_generation]
    with pytest.raises(ValueError):
        viewer.supervised_brake_step(mark, .25)
    sectors['front'].update(clearance_m=.05, trial_forward_travel_m=.8)
    with pytest.raises(ValueError):
        viewer.supervised_brake_step(mark)
    sectors['front']['clearance_m'] = .18
    sectors['left']['clearance_m'] = .11
    assert viewer.supervised_brake_step(mark)['started']
    client=viewer.app.test_client()
    assert client.get('/passage/observation').status_code == 409
    payload=dict(worker='w'*32,session_id=viewer.passage.id,action='left')
    assert client.post('/passage/decision',json=payload,headers={'X-GPU-Key':'x'*48}).status_code == 409
    viewer.plan_tick(100.02)
    assert viewer.pending_command[-2:] == (.04,0.)
    now[0]=100.90
    viewer.observation_time=now[0]
    viewer.passage.frame.update(captured_at=now[0],scan_at=now[0])
    viewer.passage.heartbeat=now[0]
    viewer.control_link['health_at']=now[0]
    viewer.control_link['odometry']['forward_mps']=.03
    viewer.plan_tick(now[0])
    assert viewer.pending_command[-2:] == (.04,0.) and viewer.passage.until == pytest.approx(101.30)
    now[0]=101.31
    viewer.observation_time=now[0]
    viewer.passage.frame.update(captured_at=now[0],scan_at=now[0])
    viewer.passage.heartbeat=now[0]
    viewer.plan_tick(now[0])
    assert viewer.passage.id and viewer.pending_command[-2:] == (0.,0.)
    for stamp in (101.5, 102.4):
        now[0]=stamp
        viewer.control_link.update(health_at=stamp, sent={'forward_mps':0,'turn_rad_s':0})
        viewer.control_link['odometry'].update(forward_mps=0., at=stamp, pose=[.027,0,0])
        viewer.passage.heartbeat=stamp
        viewer.plan_tick(stamp)
    assert viewer.passage.id is None and viewer.pending_command[-2:] == (0.,0.)
    assert '2.7 厘米' in viewer.passage.reason
    with pytest.raises(ValueError):
        viewer.supervised_brake_step(mark)


def test_status_read_only_start_idempotent_and_stop_cancels_old_requests(viewer):
    client = viewer.app.test_client()
    headers = {'X-Follow-Page': 'a'*36}
    snapshot = client.get('/status').json['start_status']
    payload = {'target': 'unlocked', 'seq': 1, 'start_status': snapshot}
    first = client.post('/follow', json=payload, headers=headers)
    assert first.status_code == 200
    identifier = first.json['session_id']
    before = viewer.session.snapshot()
    for _ in range(20):
        assert client.get('/status').status_code == 200
    assert viewer.session.snapshot() == before
    duplicate = client.post('/follow', json=payload, headers=headers)
    assert duplicate.status_code == 200 and duplicate.json['session_id'] == identifier
    assert client.post('/follow', json={'target': None, 'seq': 2}, headers=headers).status_code == 200
    assert client.post('/follow', json=payload, headers=headers).status_code == 409
    # Old snapshot with a newer sequence must not resurrect a canceled startup.
    assert client.post('/follow', json=dict(payload, seq=3), headers=headers).status_code == 409
    assert not viewer.session.armed


def test_other_page_can_stop_and_origin_is_restricted(viewer):
    client = viewer.app.test_client()
    viewer.session.start('auto', 1.)
    assert client.post('/follow', json={'target': None}, headers={'X-Follow-Page': 'b'*36}).status_code == 200
    assert not viewer.session.armed
    assert client.post('/follow', json={'target': None}, headers={'Origin': 'https://unrelated.example'}).status_code == 403


def test_lab_mission_never_arms_on_rehearsal_and_ignores_late_results(viewer, monkeypatch):
    client = viewer.app.test_client()
    worker = 'w' * 32
    viewer.GPU_KEY_FILE = viewer.SHUTDOWN_KEY_FILE
    key = {'X-GPU-Key': 'x' * 48}
    calls = []
    monkeypatch.setattr(viewer, 'actuator_request', lambda method, path, payload: calls.append(path))
    monkeypatch.setattr(viewer, 'PASSAGE_COMMISSIONED', False)
    mark = client.get('/status').json['start_status']
    request = dict(revision='lab', start_status=mark)
    assert client.post('/lab/mission', json=request).status_code == 409
    beat = dict(worker=worker, supports_lab=True)
    assert client.post('/passage/heartbeat', json=beat, headers=key).status_code == 200
    for extra in [dict(virtual=True), dict(execute='false'), dict(blocked=[None]), dict(goal=[0., 0.])]:
        assert client.post('/lab/mission', json=dict(request, **extra)).status_code == 400
    assert client.post('/lab/mission', json=dict(request, execute=True)).status_code == 409
    res = client.post('/lab/mission', json=request)
    assert res.status_code == 200 and res.json['active'] and not res.json['execute']
    assert not calls and client.get('/passage/observation').status_code == 409
    assert client.post('/lab/mission', json=request).status_code == 409
    payload = dict(worker=worker, session_id=viewer.passage.id, action='forward')
    assert client.post('/passage/decision', json=payload, headers=key).status_code == 409
    assert client.post('/follow', json={'target': None}).status_code == 200
    assert client.post('/passage/waypoint', json=payload, headers=key).status_code == 409
    assert client.post('/lab/mission', json=request).status_code == 409
    assert calls == ['/stop'] and client.get('/status').json['lab_mission']['reason'] == '人工停止'


def test_passage_api_interlocks_and_shared_stop(viewer, tmp_path):
    client = viewer.app.test_client()
    worker = 'a'*32
    viewer.GPU_KEY_FILE = tmp_path/'gpu.key'
    viewer.GPU_KEY_FILE.write_text('g'*48)
    key = {'X-GPU-Key':'g'*48}
    assert client.post('/passage/heartbeat', json={'worker':worker}).status_code == 403
    assert client.post('/passage/heartbeat', json={'worker':worker}, headers=key).status_code == 200
    payload = dict(task='通行', execute=True, start_status=client.get('/status').json['start_status'])
    assert client.post('/passage/start', json=payload).status_code == 409
    payload['execute'] = False
    assert client.post('/passage/start', json=payload).status_code == 200
    page = client.get('/status').json
    assert client.post('/follow', json=dict(target='unlocked', seq=1, start_status=page['start_status']),
                       headers={'X-Follow-Page':'b'*36}).status_code == 409
    assert client.post('/follow', json=dict(target=None)).status_code == 200
    assert not client.get('/status').json['passage']['session_id']
    assert client.post('/passage/start', json=payload).status_code == 409


def test_shutdown_requires_confirmation_and_does_not_run_on_invalid_request(viewer, monkeypatch):
    monkeypatch.setattr(viewer.subprocess, 'run', lambda *a, **kw: pytest.fail('must not shut down'))
    assert viewer.app.test_client().post('/shutdown', json={}).status_code == 400


def test_status_is_read_only_and_shutdown_requires_independent_credential(viewer, monkeypatch):
    client = viewer.app.test_client()
    viewer.session.start('auto', viewer.time.monotonic())
    monkeypatch.setattr(viewer, 'actuator_request', lambda *a: pytest.fail('unauthorized control'))
    status = client.get('/status')
    assert viewer.SHUTDOWN_KEY_FILE.read_bytes() not in status.data
    request = {'confirm': 'shutdown-host', 'boot_id': status.json['start_status'][0]}
    assert client.post('/shutdown', json=request).status_code == 403
    assert client.post('/shutdown', json=dict(request, operator_key='wrong')).status_code == 403
    viewer.SHUTDOWN_KEY_FILE.unlink()
    assert client.post('/shutdown', json=request).status_code == 503
    assert viewer.session.armed and not viewer.shutting_down


def test_planner_progresses_during_blocked_io_and_coalesces_plans(viewer, monkeypatch):
    import threading
    entered, release = threading.Event(), threading.Event()
    def slow_bridge(*args):
        entered.set()
        assert release.wait(2)
        return {'ok': True}
    monkeypatch.setattr(viewer, 'actuator_request', slow_bridge)
    now = viewer.time.monotonic()
    viewer.plan_tick(now)
    sender = threading.Thread(target=viewer.send_latest_command)
    sender.start()
    try:
        assert entered.wait(1)
        viewer.plan_tick(now + .05)
        viewer.plan_tick(now + .10)
        assert viewer.pending_command[0] == now + .10
        assert viewer.state['control_tick_at'] == now + .10
    finally:
        release.set()
        sender.join(2)
    assert not sender.is_alive()


def test_cancelled_plan_is_discarded_at_dispatch(viewer, monkeypatch):
    viewer.plan_tick(viewer.time.monotonic())
    assert viewer.app.test_client().post('/follow', json={'target': None}).status_code == 200
    monkeypatch.setattr(viewer, 'actuator_request', lambda *a: pytest.fail('dispatch after stop'))
    viewer.send_latest_command()
    assert viewer.pending_command is None


def test_dispatch_uses_bridge_clock_and_zeroes_delayed_or_failed_plans(viewer, monkeypatch):
    client = viewer.app.test_client()
    clock = [100.]
    monkeypatch.setattr(viewer.time, 'monotonic', lambda: clock[0])
    viewer.control_link.update(health_at=clock[0], bridge_time=40.)
    result = client.post('/follow', headers={'X-Follow-Page': 'a'*36}, json={
        'target': 'unlocked', 'seq': 1, 'start_status': client.get('/status').json['start_status']})
    assert result.status_code == 200
    commands = []
    monkeypatch.setattr(viewer, 'actuator_request', lambda method, path, data: commands.append(data))
    for t in (100.05, 100.10, 100.15, 100.20):
        clock[0] = viewer.observation_time = t
        viewer.observations, viewer.observation_sensors = scene(t, distance=2.)
        viewer.plan_tick(t)
        viewer.send_latest_command()
    assert commands[-1]['active'] and 0 < commands[-1]['forward_mps'] <= .07
    assert commands[-1]['arm_id'] == 'test-arm' and commands[-1]['plan_at'] == pytest.approx(40.20)

    viewer.plan_tick(clock[0])
    clock[0] += .15
    viewer.send_latest_command()
    assert not commands[-1]['active']

    def fail_update(*args, **kwargs):
        raise RuntimeError('test planning failure')

    monkeypatch.setattr(viewer.session, 'update', fail_update)
    viewer.plan_tick(clock[0])
    viewer.send_latest_command()
    assert viewer.follow['state'] == 'fault_paused' and not commands[-1]['active']


def test_one_odometry_sample_cannot_confirm_shutdown(viewer, monkeypatch):
    now = [100.]
    monkeypatch.setattr(viewer.time, 'monotonic', lambda: now[0])
    monkeypatch.setattr(viewer.time, 'sleep', lambda seconds: now.__setitem__(0, now[0]+seconds))
    monkeypatch.setattr(viewer.subprocess, 'run', lambda *a, **kw: pytest.fail('must not shut down'))
    def bridge(method, path, *args):
        return dict(active=False, sent={'forward_mps': 0., 'turn_rad_s': 0.},
                    odometry={'at': 100., 'age_s': now[0]-100., 'forward_mps': 0., 'turn_rad_s': 0.})
    viewer.actuator_request = bridge
    response = viewer.app.test_client().post('/shutdown', json={
        'confirm': 'shutdown-host', 'boot_id': viewer.BOOT_MARKER, 'operator_key': 'x'*48})
    assert response.status_code == 503 and not viewer.shutting_down


def test_shutdown_only_after_continuously_stopped_odometry(viewer, monkeypatch):
    calls = []
    now = [100.]
    monkeypatch.setattr(viewer.time, 'monotonic', lambda: now[0])
    monkeypatch.setattr(viewer.time, 'sleep', lambda seconds: now.__setitem__(0, now[0]+seconds))
    monkeypatch.setattr(viewer.subprocess, 'run', lambda argv, **kw: calls.append(argv))
    health = dict(active=False, sent={'forward_mps': 0., 'turn_rad_s': 0.},
                  odometry={'age_s': .01, 'forward_mps': 0., 'turn_rad_s': 0.})
    def bridge(method, path, *args):
        if path == '/health':
            health['odometry']['at'] = now[0] - health['odometry']['age_s']
            return health
        return {'ok': True}
    viewer.actuator_request = bridge
    response = viewer.app.test_client().post('/shutdown', json={'confirm': 'shutdown-host', 'boot_id': viewer.BOOT_MARKER, 'operator_key': 'x'*48})
    assert response.status_code == 200 and now[0] >= 100.3
    assert calls == [['sudo', '-n', 'systemctl', 'poweroff']]


def test_shutdown_rejects_moving_or_stale_odometry(viewer, monkeypatch):
    now = [100.]
    monkeypatch.setattr(viewer.time, 'monotonic', lambda: now[0])
    monkeypatch.setattr(viewer.time, 'sleep', lambda seconds: now.__setitem__(0, now[0]+seconds))
    monkeypatch.setattr(viewer.subprocess, 'run', lambda *a, **kw: pytest.fail('must not shut down'))
    health = dict(active=False, sent={'forward_mps': 0., 'turn_rad_s': 0.},
                  odometry={'age_s': 3., 'forward_mps': .1, 'turn_rad_s': 0.})
    def bridge(method, path, *args):
        if path == '/health':
            health['odometry']['at'] = now[0] - health['odometry']['age_s']
            return health
        return {'ok': True}
    viewer.actuator_request = bridge
    response = viewer.app.test_client().post('/shutdown', json={'confirm': 'shutdown-host', 'boot_id': viewer.BOOT_MARKER, 'operator_key': 'x'*48})
    assert response.status_code == 503 and not viewer.shutting_down
