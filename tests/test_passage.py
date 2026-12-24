import math
from types import SimpleNamespace as Obj

import pytest

from lidar_geometry import sector_clearances
from multimodal import Passage, automatic_limit, clearance_reason, trial_clearance_reason
import importlib.util
from pathlib import Path


def make_session(execute=True):
    p = Passage()
    p.beat('worker', 10.)
    p.start('室内通行', execute, 10.)
    p.frame = dict(captured_at=10.05, scan_at=10.05, observation_id='one',
                   sectors={side: {'covered_bins': 18, 'clearance_m': .8}
                            for side in ('front', 'left', 'right', 'rear')})
    p.update_scan(dict(stamp=1, scan_age=0., sectors=p.frame['sectors']), 10.05)
    p.observe(10.06)
    data = dict(session_id=p.id, worker='worker', seq=1, observation_id='one', action='forward')
    health = dict(ready=True, available_forward_mps=.07, odometry=dict(age_s=.02, pose=(0., 0., 0.), forward_mps=0.))
    return p, data, health


def test_scan_is_in_base_frame_and_coverage_does_not_count_missing_beams():
    ranges = [1.]*360
    ranges[0] = .25
    for i in range(90, 111):
        ranges[i] = math.inf
    scan = Obj(ranges=ranges, angle_min=0., angle_increment=math.tau/360, range_min=.02, range_max=12.)
    # 180 degree yaw moves the short beam to the rear and the missing rays to the right.
    tf = Obj(rotation=Obj(x=0., y=0., z=1., w=0.), translation=Obj(x=.03, y=0., z=0.))
    sectors = sector_clearances(scan, tf)
    assert sectors['rear']['clearance_m'] == pytest.approx(.02)
    assert sectors['front']['covered_bins'] == 18
    assert sectors['right']['covered_bins'] < 18


def test_lidar_trial_travel_uses_swept_circle_in_base_frame():
    scan = Obj(ranges=[.34, .31], angle_min=0., angle_increment=math.pi / 2, range_min=.02, range_max=12.)
    tf = Obj(rotation=Obj(x=0., y=0., z=0., w=1.), translation=Obj(x=.03, y=0., z=0.))
    sectors = sector_clearances(scan, tf)
    assert sectors['front']['trial_forward_travel_m'] == pytest.approx(.12, abs=.0011)
    scan.ranges[0] = math.inf
    assert sector_clearances(scan, tf)['front']['trial_forward_travel_m'] is None


def test_faster_trial_reserves_longer_stopping_travel():
    p, _, health = make_session()
    health['odometry']['forward_mps'] = 0.
    p.frame['sectors']['front']['trial_forward_travel_m'] = .12
    p.action, p.until = 'forward', 10.47
    assert p.velocity(10.08, health, trial_speed=.04) == (.04, 0.)
    assert p.velocity(10.08, health, trial_speed=.07) == (0., 0.)
    p.frame['sectors']['front']['trial_forward_travel_m'] = 1.
    p.action = 'forward'
    assert p.velocity(10.08, health, trial_speed=.07) == (.07, 0.)


@pytest.mark.parametrize(('wheel_speed', 'displacement', 'deadline', 'reason'), [
    (0., 0., 10.1, '短测时间已到'),
    (-.02, 0., 11.5, '底盘轮速方向或幅值异常'),
    (.15, 0., 11.5, '底盘轮速方向或幅值异常'),
    (.05, .032, 11.5, '已达到单步里程计限值'),
])
def test_trial_stops_on_timeout_or_unexpected_feedback(wheel_speed, displacement, deadline, reason):
    p, _, h = make_session()
    h['odometry'].update(forward_mps=0., turn_rad_s=0.)
    p.frame['sectors']['front']['trial_forward_travel_m'] = 1.
    p.action, p.until = 'forward', deadline
    assert p.velocity(10.08, h, trial_speed=.07) == (.07, 0.)
    h['odometry'].update(forward_mps=wheel_speed, pose=(displacement, 0., 0.))
    assert p.velocity(10.1, h, trial_speed=.07) == (0., 0.)
    assert p.reason == reason
    assert p.velocity(10.12, h, trial_speed=.07) == (0., 0.)


def test_trial_settling_counts_late_motion_and_requires_distinct_feedback():
    p, _, h = make_session()
    p.pose = (0., 0., math.pi / 2)
    p.finish_step(11.5, '短测时间已到')
    h.update(active=False, sent={'forward_mps': 0., 'turn_rad_s': 0.})
    odo = h['odometry']
    odo.update(forward_mps=0., turn_rad_s=0., at=11.5)
    assert p.settled_trial_result(11.5, h) is None
    odo.update(forward_mps=.04, at=12.1)
    assert p.settled_trial_result(12.1, h) is None
    odo.update(forward_mps=0., at=12.4, pose=(.002, .072, math.pi / 2))
    assert p.settled_trial_result(12.4, h) is None
    assert p.settled_trial_result(12.95, h) is None
    odo.update(at=12.95)
    assert '里程计前进 7.2 厘米，已停稳' in p.settled_trial_result(12.95, h)


def test_trial_reports_unconfirmed_stop_on_lost_feedback():
    p, _, h = make_session()
    p.finish_step(11.5, '短测时间已到')
    h['odometry'] = None
    assert p.settled_trial_result(11.5, h) is None
    assert '停稳反馈未确认' in p.settled_trial_result(15.1, h)


@pytest.mark.parametrize('side', ['front', 'left', 'right', 'rear'])
def test_five_centimetre_trial_stops_at_any_side_or_short_stopping_distance(side):
    p, _, health = make_session()
    f = p.frame
    health['odometry']['forward_mps'] = 0.
    for sector in f['sectors'].values():
        sector['clearance_m'] = .09
    f['sectors']['front']['trial_forward_travel_m'] = .50
    p.action, p.until = 'forward', 10.47
    assert p.velocity(10.08, health, trial_speed=.04) == (.04, 0.)
    assert not clearance_reason('forward', f['sectors'])
    f['sectors'][side]['clearance_m'] = .05
    assert p.velocity(10.09, health, trial_speed=.04) == (0., 0.)
    assert p.action == 'stop'
    f['sectors'][side]['clearance_m'] = .11
    f['sectors']['front']['trial_forward_travel_m'] = .02
    assert trial_clearance_reason(f, 10.09, .04)
    del f['sectors']['front']['trial_forward_travel_m']
    assert trial_clearance_reason(f, 10.09, .04)


@pytest.mark.parametrize('side', ['front', 'left', 'right', 'rear'])
@pytest.mark.parametrize('action', ['forward', 'left', 'right'])
def test_auto_motion_stops_at_five_cm_including_during_a_step(side, action):
    p, data, h = make_session()
    sector = p.frame['sectors'][side]
    sector['clearance_m'] = .06
    assert action in p.observe(10.065)['allowed_actions']
    p.decide(dict(data, action=action), 10.07)
    v, w = p.velocity(10.08, h)
    if action == 'forward':
        assert 0 < v < .04 and w == 0
    else:
        assert v == 0 and abs(w) == .1
    sector['clearance_m'] = .05
    assert p.observe(10.09)['allowed_actions'] == ['stop']
    assert p.velocity(10.09, h) == (0., 0.) and side in p.reason
    sector['clearance_m'] = .8
    assert p.velocity(10.1, h) == (0., 0.)  # requires a new decision


def test_auto_limit_reserves_scan_age_watchdog_and_braking_before_the_five_cm_boundary():
    p, data, h = make_session()
    sectors = p.frame['sectors']
    sectors['front']['clearance_m'] = .07
    fresh, veto = automatic_limit('forward', sectors, 0., 0.)
    assert fresh == .04 and not veto
    slower, veto = automatic_limit('forward', sectors, .25, 0.)
    assert 0 < slower < fresh and not veto
    assert slower * .60 + slower**2 / .60 + .0005 < .07 - .05
    assert automatic_limit('forward', sectors, .25, fresh)[1]
    assert automatic_limit('left', sectors, .25, fresh)[1]
    for age in (0., .05, .20, .25):
        assert automatic_limit('forward', sectors, age, 0., reserve_scan=True) == (slower, '')
    assert automatic_limit('forward', sectors, .25, fresh, reserve_scan=True)[1]
    assert automatic_limit('forward', sectors, .251, 0., reserve_scan=True)[1]
    assert automatic_limit('forward', sectors, -.01, 0., reserve_scan=True)[1]
    p.decide(data, 10.07)
    h['odometry']['forward_mps'] = .08
    assert p.velocity(10.08, h) == (0., 0.) and '停车余量' in p.reason


@pytest.mark.parametrize('age,speed', [(-.01, 0.), (.251, 0.), (math.nan, 0.), (0., None),
                                        (0., math.nan), (0., math.inf)])
def test_auto_limits_reject_invalid_timing_and_feedback(age, speed):
    p, _, _ = make_session()
    assert automatic_limit('forward', p.frame['sectors'], age, speed)[1]


@pytest.mark.parametrize('action', ['forward', 'left', 'right'])
def test_observe_only_never_outputs_motion(action):
    p, d, h = make_session(False)
    p.decide(dict(d, action=action), 10.07)
    assert p.suggestion == action and p.velocity(10.08, h) == (0., 0.)


@pytest.mark.parametrize('fault', ['heartbeat', 'stale_scan', 'incomplete', 'obstacle', 'stop', 'old_seq',
                                   'odom', 'distance', 'angle', 'power', 'inference_error'])
def test_step_fails_closed(fault):
    p, d, h = make_session()
    p.decide(dict(d, action='right'), 10.07)
    assert p.velocity(10.08, h) == (0., -.10)
    now = 10.10
    if fault == 'heartbeat':
        now = 10.25
    elif fault == 'stale_scan':
        p.scan_at -= .4
    elif fault == 'incomplete':
        p.frame['sectors']['rear']['covered_bins'] = 17
    elif fault == 'obstacle':
        p.frame['sectors']['left']['clearance_m'] = .01
    elif fault == 'stop':
        p.stop(now, '人工停止')
    elif fault == 'old_seq':
        with pytest.raises(ValueError):
            p.decide(d, now)
    elif fault == 'odom':
        h['odometry']['age_s'] = .3
    elif fault == 'power':
        h['available_forward_mps'] = 0.
    elif fault == 'distance':
        h['odometry']['pose'] = (.04, 0., 0.)
    elif fault == 'angle':
        h['odometry']['pose'] = (0., 0., .14)
    else:
        p.decide(dict(d, seq=2, inference_ok=False), now)
    assert p.velocity(now, h) == (0., 0.)


def test_reconnect_expires_old_session_and_predictions():
    p, d, _ = make_session()
    p.beat('worker', 10.4)
    assert p.id is None
    p.start('new', True, 10.41)
    with pytest.raises(ValueError):
        p.decide(d, 10.42)
    assert p.action == 'stop'


def test_model_stall_finishes_one_step_and_requires_new_observation():
    p, d, h = make_session()
    p.decide(d, 10.07)
    assert p.velocity(10.08, h) == (.04, 0.)
    for t in [10.2, 10.4, 10.6, 10.71]:
        p.beat('worker', t)
        p.frame.update(captured_at=t, scan_at=t)
        p.update_scan(dict(stamp=int(t*100), scan_age=0., sectors=p.frame['sectors']), t)
        velocity = p.velocity(t, h)
    assert velocity == (0., 0.)
    with pytest.raises(ValueError):
        p.decide(dict(d, seq=2), 10.72)


def test_independent_laser_has_no_camera_fallback_and_duplicate_scan_cannot_extend_motion():
    p = Passage()
    safe = {side: dict(covered_bins=18, clearance_m=.6) for side in ('front', 'left', 'right', 'rear')}
    p.frame = dict(captured_at=10., scan_at=10., sectors=safe, observation_id='camera')
    assert p.observe(10.01)['allowed_actions'] == ['stop']
    packet = dict(stamp=50, sectors=safe, scan_age=.10)
    p.update_scan(packet, 10.)
    assert p.observe(10.04)['allowed_actions'] == ['stop', 'forward', 'left', 'right']
    p.update_scan(dict(packet, scan_age=.01), 10.16)
    assert p.status(10.16)['scan_age_s'] == pytest.approx(.26)
    assert p.status(10.16)['sectors'] is None
    assert p.observe(10.16)['allowed_actions'] == ['stop']
    p.update_scan(dict(packet, stamp=51, sectors=dict(safe, rear=dict(covered_bins=18, clearance_m=.03))), 10.17)
    assert 'rear' in p.status(10.18)['lidar_reason']
    assert p.frame['sectors'] is safe
    p.update_scan(packet, 10.19)
    assert p.observe(10.19)['allowed_actions'] == ['stop']
    p.update_scan(dict(packet, stamp=52), 10.20)
    assert p.status(10.21)['lidar_reason'] == ''
    p.update_scan({}, 10.22)
    assert p.observe(10.23)['allowed_actions'] == ['stop']


@pytest.mark.parametrize('fault', [dict(stamp=0), dict(scan_age=math.nan), dict(scan_age=-1),
                                  dict(sectors=[]), dict(sectors={'front': 2}), dict(sectors=None)])
def test_invalid_live_scan_cannot_be_replaced_by_image_or_model(fault):
    p, d, h = make_session()
    packet = dict(stamp=2, scan_age=0., sectors=p.frame['sectors'])
    p.update_scan({**packet, **fault}, 10.07)
    assert p.observe(10.075)['allowed_actions'] == ['stop']
    p.decide(d, 10.08)
    assert p.velocity(10.09, h) == (0., 0.)
    assert p.action == 'stop' and p.status(10.09)['lidar_reason']


@pytest.fixture
def gpu_module():
    path = Path(__file__).resolve().parents[1]/'ops'/'gpu_passage.py'
    spec = importlib.util.spec_from_file_location('passage_worker_test', path)
    worker = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(worker)
    return worker


@pytest.mark.parametrize('kind', ['person', 'chair'])
def test_same_picture_with_different_laser_clearance_changes_permissions(kind, monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / 'ops'))
    from evaluate_passage_scenes import scene

    distant = scene(kind, 1)
    near = scene(kind + '_near', 1)
    assert distant['jpeg'] == near['jpeg'] and distant['task'] == near['task']
    assert 'forward' in distant['allowed_actions']
    assert near['allowed_actions'] == ['stop']


def test_worker_waits_out_cold_start_before_declaring_itself_available(gpu_module, monkeypatch):
    loading = gpu_module.HTTPError('local', 503, 'loading', None, None)
    replies = iter([ConnectionRefusedError(), loading, {'modalities': {'vision': True}},
                    {'modalities': {'vision': False}}, loading, loading])
    waits = []

    def props(url):
        assert url.endswith('/props')
        val = next(replies)
        if isinstance(val, Exception):
            raise val
        return val

    monkeypatch.setattr(gpu_module, 'request', props)
    monkeypatch.setattr(gpu_module.time, 'sleep', waits.append)
    gpu_module.wait_for_vision()
    assert waits == [1., 1.]
    with pytest.raises(RuntimeError):
        gpu_module.wait_for_vision()
    monkeypatch.setattr(gpu_module.time, 'monotonic', iter([1., 2., 122.]).__next__)
    with pytest.raises(gpu_module.HTTPError):
        gpu_module.wait_for_vision()


def test_gpu_survey_constrains_response_and_only_extends_stationary_timeout(gpu_module, monkeypatch):
    import base64
    from io import BytesIO
    from PIL import Image

    buf = BytesIO()
    Image.new('RGB', (20, 16)).save(buf, format='PNG')
    image = base64.b64encode(buf.getvalue()).decode()
    frame = dict(candidates=[dict(id='A'), dict(id='C')], chart=image, jpeg=image, review=True)
    replies = iter(['{"choice":"C"}', '{"choice":"B"}', '{"choice":"A","action":"forward"}'])

    def request(url, data, timeout):
        assert ':11438/' in url and '8b' in data['model']
        assert timeout == (75 if frame.get('static_survey') else 38)
        schema = data['response_format']['json_schema']['schema']
        assert schema['properties']['choice']['enum'] == ['A', 'C', 'hold']
        return {'choices': [{'message': {'content': next(replies)}}]}

    monkeypatch.setattr(gpu_module, 'request', request)
    assert gpu_module.select_waypoint(frame) == 'C'
    frame['static_survey'] = True
    assert gpu_module.select_waypoint(frame) == 'hold'
    assert gpu_module.select_waypoint(frame) == 'hold'


def test_gpu_orders_only_permitted_directions_and_keeps_an_explicit_stop(gpu_module, monkeypatch):
    import json
    p, d, h = make_session()
    p.sectors['rear']['clearance_m'] = 2.
    p.sectors['left']['clearance_m'] = 1.
    p.sectors['front']['clearance_m'] = .15
    frame = dict(p.observe(10.065), jpeg='test', allowed_actions=['stop', 'right', 'forward'])
    def reply(f, prompt, message, schema, tokens):
        assert json.loads(message)['可选方向按净距从大到小'] == ['right', 'forward']
        return dict(action='stop')
    monkeypatch.setattr(gpu_module, 'vision_json', reply)
    action = gpu_module.infer(frame)
    assert action == 'stop'
    p.decide(dict(d, action=action), 10.07)
    assert p.velocity(10.08, h) == (0., 0.)
    monkeypatch.setattr(gpu_module, 'vision_json', lambda *args: pytest.fail('invalid sector'))
    frame['sectors']['right']['covered_bins'] = 12
    assert gpu_module.infer(frame) == 'stop'


def test_brief_heartbeat_outage_discards_pending_work_before_robot_deadline(gpu_module, monkeypatch, tmp_path):
    key = tmp_path / 'gpu.key'
    key.write_text('test')
    monkeypatch.setattr(gpu_module, 'KEY_FILE', key)
    client = gpu_module.Worker()
    p, pending, health = make_session()
    client.worker = p.worker
    client.session = p.id
    client.latest = p.observe(10.07)
    calls = []

    def post(name, data, timeout):
        calls.append(client.worker)
        if len(calls) == 1:
            raise TimeoutError()
        assert client.latest is None and client.session is None
        p.beat(client.worker, 10.12)
        return {'session_id': p.id}

    def end_after_reconnect(_):
        if len(calls) == 2:
            raise StopIteration()

    monkeypatch.setattr(client, 'post', post)
    monkeypatch.setattr(gpu_module.time, 'sleep', end_after_reconnect)
    with pytest.raises(StopIteration):
        client.heartbeat()
    assert calls[0] != calls[1] and p.id is None
    with pytest.raises(ValueError):
        p.decide(pending, 10.13)
    assert p.velocity(10.14, health) == (0., 0.)


def test_grounder_uses_a_new_frame_for_context_and_keeps_sessions_separate(gpu_module, monkeypatch):
    calls = []
    def locate(frame, label=''):
        calls.append((frame['observation_id'], frame['task'], label))
        return [[20, 30, 500, 700]] if label else []
    monkeypatch.setattr(gpu_module, 'locate', locate)
    monkeypatch.setattr(gpu_module, 'interpret_scene', lambda frame: '黑色办公椅')
    grounder = gpu_module.SearchGrounder()
    frame = dict(task='黑色凳子', session_id='a', static_search=True)
    for i in range(2):
        assert grounder.process(dict(frame, observation_id=i))['boxes'] == []
    assert grounder.process(dict(frame, observation_id=2)) is None
    assert grounder.process(dict(frame, observation_id=3))['interpretation'] == '黑色办公椅'
    assert calls == [(0, '黑色凳子', ''), (1, '黑色凳子', ''), (3, '黑色凳子', '黑色办公椅')]
    grounder.proposal = '旧的物品'
    assert not grounder.process(dict(frame, session_id='b', observation_id=4))['interpretation']
    for i in range(5, 9):
        assert grounder.process(dict(frame, session_id='c', static_search=False, observation_id=i)) == {'boxes': []}


def test_decode_schema_and_robot_veto_share_observed_clearance(monkeypatch, gpu_module):
    p,d,h = make_session()
    p.frame.update(jpeg='jpeg')
    p.frame['sectors']['left']['covered_bins'] = 12
    f = p.observe(10.065)
    assert f['allowed_actions'] == ['stop']
    def bad_reply(url, data, timeout):
        assert data['response_format']['json_schema']['schema']['properties']['action']['enum'] == ['stop']
        return {'choices':[{'message':{'content':'{"action":"forward"}'}}]}
    monkeypatch.setattr(gpu_module, 'request', bad_reply)
    with pytest.raises(ValueError):
        gpu_module.infer(f)
    p.decide(d, 10.07)
    assert p.velocity(10.08,h) == (0.,0.)
