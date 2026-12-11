import math

import pytest

from teleop import INPUT_TIMEOUT, OdomTrail, Teleop


def scene(now):
    frame = dict(observation_id='first', captured_at=now, scan_at=now, sectors={
        side: dict(covered_bins=18, clearance_m=.9) for side in ('front', 'rear', 'left', 'right')
    })
    health = dict(ready=True, available_forward_mps=.07, odometry={'age_s': .05, 'at': now, 'pose': [0, 0, 0]})
    return frame, health


def begin(now, axes):
    drive = Teleop()
    frame, health = scene(now)
    drive.offered_frame(frame)
    command = dict(token=drive.start(now), seq=1, forward=axes[0], turn=axes[1], frame='first')
    drive.input(command, now)
    return drive, command, frame, health


@pytest.mark.parametrize('axes,expected', [
    ((1, 0), (.07, 0.)), ((-1, 0), (-.04, 0.)), ((0, 1), (0., .15)),
    ((0, -1), (0., -.15)), ((1, 1), (.07, .15)), ((-1, -1), (-.04, -.15)),
])
def test_keys_respect_signed_limits_and_deadman(axes, expected):
    drive, cmd, frame, health = begin(10., axes)
    assert drive.velocity(frame, health, 10.01) == expected
    assert drive.velocity(frame, health, 10.+INPUT_TIMEOUT+.001) == (0., 0.)
    assert drive.token is None
    with pytest.raises(ValueError):
        drive.input(dict(cmd, seq=2), 10.24)


@pytest.mark.parametrize('failure', ['rear_obstacle', 'turn_obstacle', 'incomplete', 'stale_scan', 'stale_odom',
                                     'low_battery', 'unseen_frame', 'stale_display'])
def test_reverse_requires_current_video_and_clear_swept_space(failure):
    drive, cmd, frame, health = begin(10., (-1, 1))
    now = 10.05
    if failure == 'rear_obstacle':
        frame['sectors']['rear']['clearance_m'] = .2
    elif failure == 'turn_obstacle':
        frame['sectors']['left']['clearance_m'] = .2
    elif failure == 'incomplete':
        frame['sectors']['rear']['covered_bins'] = 14
    elif failure == 'stale_scan':
        frame['scan_at'] -= .3
    elif failure == 'stale_odom':
        health['odometry']['age_s'] = .35
    elif failure == 'low_battery':
        health['available_forward_mps'] = 0.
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
    assert drive.velocity(frame, health, now+.01) == (-.04, .15)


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
