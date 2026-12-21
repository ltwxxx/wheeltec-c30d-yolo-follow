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
    run.accept(p, reply, 74.)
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
