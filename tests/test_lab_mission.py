from dataclasses import replace
import json
import math
from types import SimpleNamespace

import numpy as np
import pytest

import lab_mission as lab
from multimodal import Passage
from room_grid import RoomGrid


def survey(execute=True):
    p = Passage()
    p.beat('worker', 10.)
    p.start('补图', execute, 10.)
    p.frame = dict(captured_at=10., jpeg='frame')
    sectors = {name: dict(covered_bins=18, clearance_m=.25) for name in ('front', 'left', 'rear', 'right')}
    p.update_scan(dict(stamp=9, scan_age=.01, sectors=sectors), 10.)
    health = dict(ready=True, available_forward_mps=.07, sent=dict(forward_mps=0., turn_rad_s=0.),
                  odometry=dict(age_s=.01, pose=[0., 0., 0.], forward_mps=0., turn_rad_s=0.))
    grid = RoomGrid(np.zeros((80, 80), dtype=np.int8), .05, [-2., -2., 0.])
    scene = lab.Scene(dict(image='old', revision='r'), grid, grid, [0., 0., 0.],
                      np.zeros(grid.cells.shape, bool), 12, 9.99)
    run = lab.LabMission(p, 'r', None, [], 10.)
    run.update(scene, 10.)
    option = dict(id='C', xy=[.4, 0.], yaw=0., visible=7, distance=.4, min_gap_m=.2)
    run.rank(p, scene, [option], 'map', True, 1, 10.)
    data = dict(worker='worker', session_id=p.id, seq=1, observation_id=run.job['observation_id'],
                choice='C', inference_ok=True, infer_ms=2510)
    return p, run, scene, health, data


PATH = [[.1, 0.], [.2, 0.], [.3, 0.], [.4, 0.]]


def test_stationary_survey_waits_for_cold_start_but_cannot_drive():
    p, run, scene, health, reply = survey(False)
    assert run.job['static_survey']
    for i in range(1, 65):
        p.beat('worker', 10. + i)
        assert run.tick(p, health, 10. + i, '') == (0., 0.)
    run.accept(p, dict(reply, infer_ms=63000), 74.)
    assert run.infer_ms == 63000
    with pytest.raises(ValueError):
        run.accept(p, reply, 74.)
    run.install(p, replace(scene, stamp=20, at=74.), PATH, 74.1)
    assert run.stage == 'done' and run.planned_m == pytest.approx(.4)
    assert not p.id and not p.execute and p.action == 'stop'


@pytest.mark.parametrize('bad', [dict(seq=0), dict(worker='expired'), dict(session_id='old'),
                                 dict(observation_id='old')])
def test_stale_waypoint_is_rejected(bad):
    p, run, _, _, reply = survey()
    with pytest.raises(ValueError):
        run.accept(p, dict(reply, **bad), 10.02)
    assert run.stage == 'rank' and p.action == 'stop'


@pytest.mark.parametrize('bad', [dict(choice='A'), dict(choice='hold'), dict(action='forward'),
                                 dict(inference_ok=False), dict(xy=[.4, 0.])])
def test_robot_accepts_only_the_offered_waypoint_ids(bad):
    p, run, _, _, reply = survey()
    run.accept(p, dict(reply, **bad), 10.02)
    assert run.stage == 'stopped' and p.id is None


@pytest.mark.parametrize('problem', ['stop', 'map', 'pose', 'gap', 'unknown', 'nan', 'shortcut'])
def test_recheck_after_planner(problem):
    p, run, scene, _, reply = survey()
    run.accept(p, reply, 10.01)
    path = PATH
    if problem == 'stop':
        run.end(p, 10.02, '人工停止')
    elif problem == 'map':
        scene.snapshot['image'] = 'new'
    elif problem == 'pose':
        scene.pose[0] = .05
    elif problem in ('gap', 'unknown'):
        scene.masked.cells[44, 46] = 100 if problem == 'gap' else -1
    elif problem == 'nan':
        path = [[math.nan, 0.]]
    else:
        path = [PATH[-1]]
    run.install(p, scene, path, 10.04)
    assert run.stage == 'stopped' and p.id is None


@pytest.mark.parametrize('cause', ['lidar', 'stale_scan', 'stale_map', 'battery', 'camera', 'heartbeat', 'odom'])
def test_motion_stops_on_fault_and_does_not_restart(cause):
    p, run, scene, health, reply = survey()
    run.accept(p, reply, 10.01)
    run.install(p, scene, PATH, 10.04)
    run.update(replace(scene, at=10.05, stamp=13), 10.06)
    assert run.tick(p, health, 10.07, '') == (0., 0.)
    for i in range(1, 13):
        now = 10.06 + i / 10
        p.beat('worker', now)
        p.frame['captured_at'] = p.scan_at = now
        run.update(replace(scene, stamp=13 + i, at=now - .02), now)
        velocity = run.tick(p, health, now, '')
    assert velocity == (.04, 0.)
    if cause == 'lidar':
        p.sectors['rear']['clearance_m'] = .05
    elif cause == 'stale_map':
        run.scene.at -= 1.
    elif cause == 'stale_scan':
        p.scan_at -= 1.
    elif cause == 'heartbeat':
        p.heartbeat -= .25
    elif cause == 'camera':
        p.frame['captured_at'] -= 1.
    elif cause == 'battery':
        health['available_forward_mps'] = 0.
    else:
        health['odometry']['age_s'] = 1.
    assert run.tick(p, health, now + .01, '') == (0., 0.)
    assert p.id is None and run.stage == 'stopped'
    p.beat('worker', now + .02)
    assert run.tick(p, health, now + .02, '') == (0., 0.)


def test_scan_replay_cannot_renew_fix_and_discontinuities_are_rejected():
    _, run, scene, _, _ = survey()
    run.update(replace(scene, at=12.), 12.)
    assert run.guard(12.)
    with pytest.raises(ValueError):
        run.update(replace(scene, stamp=99, pose=[0., 0., .5]), 12.)
    with pytest.raises(ValueError):
        run.update(replace(scene, snapshot=dict(revision='different')), 12.)


def test_planning_keeps_recent_returns_and_the_live_veto_independent():
    p, run, scene, _, reply = survey()
    hit = np.zeros_like(scene.hits)
    hit[41, 46] = True
    run.update(replace(scene, hits=hit, stamp=13), 10.02)
    run.accept(p, reply, 10.04)
    fresh = replace(scene, stamp=14, at=10.05)
    run.update(fresh, 10.06)
    assert lab.checked_path(fresh, PATH, PATH[-1])
    assert not lab.checked_path(run.planning_scene(fresh), PATH, PATH[-1])
    assert not fresh.hits.any() and not fresh.masked.cells.any()
    # Repeated HTTP reads cannot clear a recent return.
    for i in range(5):
        run.update(fresh, 10.07 + i * .01)
    assert not lab.checked_path(run.planning_scene(fresh), PATH, PATH[-1])
    for i in range(3):
        run.update(replace(fresh, stamp=15 + i), 10.13 + i * .01)
    assert lab.checked_path(run.planning_scene(fresh), PATH, PATH[-1])
    fresh.masked.cells[40, 49] = 100
    run.install(p, fresh, PATH, 10.16)
    assert not run.active(p)


def test_delayed_wheel_feedback_cannot_stack_steps_or_reuse_stale_zero():
    p, run, scene, health, reply = survey()
    run.accept(p, reply, 10.01)
    run.install(p, scene, PATH, 10.04)
    odo = health['odometry']

    def tick(i, speed=0., repeat=False):
        now = 10.1 + i * .1
        p.beat('worker', now)
        p.frame['captured_at'] = p.scan_at = now
        run.update(replace(scene, at=now - .01, stamp=15 + i), now)
        health['sent']['at'] = now - .01
        odo['forward_mps'] = speed
        if not repeat:
            odo['at'] = now - .02
        return run.tick(p, health, now, '')

    for i in range(10):
        assert tick(i) == (0., 0.)
    assert tick(10) == (.04, 0.)
    for i in range(11, 17):
        assert tick(i) == (.04, 0.)
    # No response for 1.3 s from the start of a 620 ms pulse.
    for i in range(17, 23):
        assert tick(i) == (0., 0.)
    assert tick(23, .038) == (0., 0.)
    odo['pose'] = [.015, 0., 0.]
    assert tick(24) == (0., 0.)
    for i in range(25, 32):
        assert tick(i, repeat=True) == (0., 0.)
    for i in range(32, 37):
        assert tick(i) == (0., 0.)
    assert tick(37) == (.04, 0.)


@pytest.mark.parametrize('action', ['forward', 'left', 'right'])
def test_missing_and_reverse_feedback_end_survey(action):
    for reverse in (False, True):
        p, run, scene, health, reply = survey()
        run.accept(p, reply, 10.01)
        run.install(p, scene, PATH, 10.04)
        run.step_at, run.step_start, run.last_step = 10.06, action, 10.68
        health['odometry'].update(at=11., forward_mps=-.03 if action == 'forward' else 0.,
                                  turn_rad_s=.1 if action == 'right' else -.1)
        if not reverse:
            health['odometry'].update(forward_mps=0., turn_rad_s=0.)
            assert not run.step_feedback(p, health, 11.) and run.active(p)
            assert not run.step_feedback(p, health, 14.2)
        else:
            assert not run.step_feedback(p, health, 11.)
        assert run.stage == 'stopped' and not p.id


def test_nav2_prefers_wider_connected_space_without_reopening_blocked_cells():
    _, _, scene, _, _ = survey()
    cells = np.zeros((80, 80), np.int8)
    cells[40, 30] = 100
    scene.masked = RoomGrid(cells, .05, [-2., -2., 0.])
    wide = lab.navigation_mask(scene, [.4, 0.])
    assert wide[40, 40] and not wide[42, 36] and not wide[40, 30]
    assert lab.navigation_mask(scene, [-.5, 0.]) is None
    assert lab.navigation_mask(scene, [-3., 0.]) is None
    # Only a single centreline fits the full margin. Wider space is unavailable.
    cells[[33, 47], :] = 100
    scene.masked = scene.grid = RoomGrid(cells, .047, [-1.88, -1.88, 0.])
    narrow = lab.navigation_mask(scene, [.4, 0.])
    assert narrow[40, 44] and not narrow[39, 44] and not narrow[40, 30]


def test_navfn_isolated_planner_and_cell_alignment(monkeypatch):
    _, _, scene, _, _ = survey()

    def planner(cmd, **kwargs):
        assert 'ROS_DOMAIN_ID=68' in cmd and 'ROS_LOCALHOST_ONLY=1' in cmd
        job = json.loads(kwargs['input'])
        assert job['origin'] == [-1.975, -1.975, 0.]
        assert 'cmd_vel' not in str(cmd) and 'cmd_vel' not in str(job)
        return SimpleNamespace(stdout=json.dumps({'path': PATH}))

    monkeypatch.setattr(lab.subprocess, 'run', planner)
    assert lab.nav_path(scene, PATH[-1]) == PATH
    assert scene.grid.origin == [-2., -2., 0.]
