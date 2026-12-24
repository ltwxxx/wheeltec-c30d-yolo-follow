import math

import pytest

from teleop import INPUT_TIMEOUT, OdomTrail, Teleop, drive_limits, drive_unavailable


def scene(now):
    frame = dict(observation_id='first', captured_at=now, scan_at=now, sectors={
        side: dict(covered_bins=18, clearance_m=.9) for side in ('front', 'rear', 'left', 'right')
    })
    health = dict(ready=True, manual_limits=dict(linear_mps=.25, turn_rad_s=1., spin_rad_s=1.8,
                                                reason='', low_voltage_protection=False),
                  odometry={'age_s': .05, 'at': now, 'pose': [0, 0, 0]})
    return frame, health


def begin(now, axes):
    drive = Teleop()
    frame, health = scene(now)
    drive.offered_frame(frame)
    command = dict(token=drive.start(now), seq=1, forward=axes[0], turn=axes[1], frame='first')
    drive.input(command, now)
    return drive, command, frame, health


@pytest.mark.parametrize('axes,expected', [
    ((1, 0), (.25, 0.)), ((-1, 0), (-.25, 0.)), ((0, 1), (0., 1.8)),
    ((0, -1), (0., -1.8)), ((1, 1), (.25, 1.)), ((1, -1), (.25, -1.)),
    ((-1, 1), (-.25, 1.)), ((-1, -1), (-.25, -1.)),
])
def test_nearby_obstacles_do_not_override_manual_keys_or_deadman(axes, expected):
    drive, cmd, frame, health = begin(10., axes)
    for sector in frame['sectors'].values():
        sector['clearance_m'] = .01
    assert drive.velocity(frame, health, 10.01) == expected
    assert drive.velocity(frame, health, 10.+INPUT_TIMEOUT+.001) == (0., 0.)
    assert drive.token is None
    with pytest.raises(ValueError):
        drive.input(dict(cmd, seq=2), 10.24)


@pytest.mark.parametrize('radar', [
    {}, {'scan_at': 10., 'sectors': None},
    {'scan_at': 10., 'sectors': {'rear': {'covered_bins': 3, 'clearance_m': .02}}},
    {'scan_at': 1., 'sectors': {'rear': {'covered_bins': 18, 'clearance_m': .8}}},
])
def test_manual_takeover_and_driving_with_missing_partial_or_stale_scan(radar):
    drive, _, _, health = begin(10., (-1, 1))
    frame = dict(observation_id='first', captured_at=10., **radar)
    assert drive_unavailable(frame, health, 10.05, starting=True) == ''
    assert drive.velocity(frame, health, 10.05) == (-.25, 1.)


@pytest.mark.parametrize('failure', ['stale_camera', 'stale_odom', 'low_battery', 'unseen_frame', 'stale_display'])
def test_manual_drive_stops_for_video_chassis_and_power_faults(failure):
    drive, cmd, frame, health = begin(10., (-1, 1))
    now = 10.05
    if failure == 'stale_camera':
        frame['captured_at'] -= .4
    elif failure == 'stale_odom':
        health['odometry']['age_s'] = .35
    elif failure == 'low_battery':
        health['manual_limits'] = dict(linear_mps=0., turn_rad_s=0., reason='低电压保护', low_voltage_protection=True)
    elif failure == 'unseen_frame':
        drive.input(dict(cmd, seq=2, frame='never offered'), now)
    else:
        for now in [10.1, 10.2, 10.3, 10.4]:
            frame['captured_at'] = frame['scan_at'] = now
            drive.input(dict(cmd, seq=int(round(now*10))), now)
    assert drive.velocity(frame, health, now) == (0., 0.)
    assert drive.blocked
    frame, health = scene(now)
    drive.offered_frame(frame)
    drive.input(dict(cmd, seq=200), now)
    assert drive.velocity(frame, health, now) == (0., 0.)
    drive.input(dict(cmd, seq=201, forward=0, turn=0), now)
    drive.input(dict(cmd, seq=202), now+.01)
    assert drive.velocity(frame, health, now+.01) == (-.25, 1.)


def test_browser_timeout_never_masks_camera_loss_or_resumes_a_held_key():
    drive, cmd, frame, health = begin(10., (1, 0))
    for seq, now in enumerate([10.1, 10.2, 10.3, 10.351], 2):
        drive.input(dict(cmd, seq=seq), now)
    assert drive.velocity(frame, health, now) == (0., 0.)
    assert drive.reason == '车头画面已过期，松键后重试'

    drive, cmd, _, health = begin(20., (1, 0))
    for seq, now in enumerate([20.1, 20.2, 20.3, 20.351], 2):
        frame = dict(observation_id=str(seq), captured_at=now)
        drive.offered_frame(frame)
        drive.input(dict(cmd, seq=seq), now)
    assert drive.velocity(frame, health, now) == (0., 0.)
    assert drive.reason == '浏览器画面已过期，松键后重试'
    drive.input(dict(cmd, seq=6, frame=frame['observation_id']), now+.01)
    assert drive.velocity(frame, health, now+.01) == (0., 0.)


def test_independent_rgb_does_not_replace_the_driver_ack_or_refresh_duplicate_exposures():
    drive = Teleop()
    _, health = scene(10.)
    first = dict(preview=True, observation_id='shown', captured_at=10.)
    drive.offered_frame(first)
    cmd = dict(token=drive.start(10.), seq=1, forward=1, turn=0, frame='shown')
    drive.input(cmd, 10.)
    assert drive.velocity(None, health, 10.02) == (.25, 0.)
    drive.offered_frame(dict(first, captured_at=10.15))
    assert drive.drive_frame(None, 10.16)['captured_at'] == 10.
    for seq, now in enumerate([10.16, 10.32, 10.36], 2):
        drive.offered_frame(dict(first, observation_id='other' + str(seq), captured_at=now))
        drive.input(dict(cmd, seq=seq), now)
    assert drive.velocity(None, health, 10.36) == (0., 0.)
    assert drive.reason == '浏览器画面已过期，松键后重试'
    drive.input(dict(cmd, seq=5, frame='other4'), 10.37)
    assert drive.velocity(None, health, 10.37) == (0., 0.)
    drive.input(dict(cmd, seq=6, forward=0), 10.38)
    drive.input(dict(cmd, seq=7, frame='other4'), 10.39)
    assert drive.velocity(None, health, 10.39) == (.25, 0.)
    health['odometry']['age_s'] = .26
    assert drive.velocity(None, health, 10.40) == (0., 0.)
    assert drive.reason == '等待新的里程计数据，松键后重试'


def test_pivot_uses_legacy_bridge_turn_limit_and_rejects_invalid_new_limit():
    drive, _, frame, health = begin(10., (0, -1))
    del health['manual_limits']['spin_rad_s']
    health['manual_limits']['turn_rad_s'] = .18
    assert drive.velocity(frame, health, 10.02) == (0., -.18)
    health['manual_limits']['spin_rad_s'] = float('nan')
    assert drive.velocity(frame, health, 10.03) == (0., 0.)


def test_manual_drive_uses_new_limits_on_each_tick_and_stops_if_the_bridge_is_unavailable():
    drive, _, frame, health = begin(10., (-1, 1))
    for limit in (.25, .10, .07):
        health['manual_limits'] = dict(linear_mps=limit, turn_rad_s=.2, reason='')
        assert drive.velocity(frame, health, 10.01) == (-limit, .2)
    health.pop('manual_limits')
    assert drive_unavailable(frame, health, 10.02, starting=True)
    assert drive.velocity(frame, health, 10.02) == (0., 0.)
    health.update(manual_limits=dict(linear_mps=.25, turn_rad_s=.25, reason=''), ready=False)
    assert drive_limits(health)['linear_mps'] == drive_limits(health)['turn_rad_s'] == 0.


def test_late_keydown_and_other_tab_cannot_undo_keyup():
    drive, cmd, frame, health = begin(10., (1, 0))
    drive.input(dict(cmd, seq=3, forward=0), 10.05)
    with pytest.raises(ValueError):
        drive.input(dict(cmd, seq=2), 10.06)
    with pytest.raises(ValueError):
        drive.input(dict(cmd, seq=4, token='other tab'), 10.07)
    assert drive.velocity(frame, health, 10.08) == (0., 0.)


def test_trail_uses_distinct_measured_poses_and_breaks_at_missing_feedback():
    trail = OdomTrail()
    def observe(t, x, y, angle=math.pi/2):
        trail.observe(dict(age_s=0., at=t, pose=(x, y, angle)))
    observe(10, 5, 6)
    observe(10, 5, 7)
    observe(10.1, 5, 6, 0)
    assert len(trail.points) == 1 and trail.pose[2] == -math.pi/2
    observe(10.3, 5, 6.05)
    change = trail.snapshot(trail.id, 1)
    assert change['points'] == [[.05, 0., 0]]
    assert change['distance_m'] == .05
    observe(14, 4.8, 6)
    assert trail.points[-1] == [0., .2, 1] and trail.distance == pytest.approx(.05)
    assert trail.snapshot('old', 2)['offset'] == 0
