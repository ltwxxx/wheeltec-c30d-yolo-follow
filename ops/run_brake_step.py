"""Record a single supervised low-speed ground test on the robot."""

import argparse
import json
import math
import os
import socket
import time
from urllib.request import urlopen


def read(port, name):
    with urlopen(f'http://127.0.0.1:{port}/{name}', timeout=.7) as response:
        return json.load(response)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--supervised', required=True, action='store_true',
                        help='operator is beside the robot and the level floor is clear')
    parser.add_argument('--speed', type=float, choices=(.04, .07), default=.04, help='short-test speed in m/s')
    args = parser.parse_args()
    status = read(18769, 'status')
    mark = status['start_status']
    # The robot checks the latest scan under its control lock at start and on every tick.
    start_pose = read(18768, 'health')['odometry']['pose']
    with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as local:
        local.settimeout(1)
        local.connect('\0wheeltec-brake-' + str(os.getuid()) + '-' + mark[0])
        local.send(json.dumps(dict(op='supervised-forward-stop', start_status=mark, speed=args.speed)).encode())
        reply = json.loads(local.recv(1024))
        if not reply.get('started'):
            raise SystemExit(reply.get('error', 'Trial rejected'))

    # The robot owns the pulse deadline independently of this read-only recorder.
    start = time.monotonic()
    commands, odometry = {}, {}
    quiet_since = None
    max_seconds = reply.get('max_seconds', .4)
    session_id = reply.get('session_id')
    while time.monotonic() - start < max_seconds + 4:
        h = read(18768, 'health')
        cmd, odo = h['sent'], h['odometry']
        commands[cmd['at']] = cmd['forward_mps']
        odometry[odo['at']] = odo['forward_mps']
        quiet = (not h['active'] and not cmd['forward_mps'] and not cmd['turn_rad_s']
                 and odo['age_s'] < .15 and abs(odo['forward_mps']) < .008 and abs(odo['turn_rad_s']) < .02)
        if quiet and time.monotonic() - start > max_seconds:
            if quiet_since is None:
                quiet_since = odo['at']
            if odo['at'] - quiet_since >= .5 and (
                    session_id is None or read(18769, 'status')['passage']['session_id'] != session_id):
                break
        else:
            quiet_since = None
        time.sleep(.01)
    else:
        raise SystemExit('Stationary chassis feedback could not be verified')
    dx, dy = (odo['pose'][i] - start_pose[i] for i in (0, 1))
    forward_mm = 1000 * (dx * math.cos(start_pose[2]) + dy * math.sin(start_pose[2]))
    first_command = min((at for at, v in commands.items() if v > 0), default=None)
    first_motion = min((at for at, v in odometry.items() if first_command is not None and at >= first_command
                        and v >= .008), default=None)
    moved = first_motion is not None and forward_mm >= 2.
    print(json.dumps(dict(moved=moved, peak_sent_mps=max(commands.values()), distinct_odom_samples=len(odometry),
                          peak_odom_mps=max(map(abs, odometry.values())),
                          startup_ms=round((first_motion-first_command)*1000) if first_motion is not None else None,
                          forward_mm=round(forward_mm, 1),
                          odom_travel_mm=round(1000*math.dist(start_pose[:2], odo['pose'][:2]), 1),
                          final_forward_mps=cmd['forward_mps'], final_turn_rad_s=cmd['turn_rad_s'])))
    if not moved:
        raise SystemExit('No confirmed forward travel')


if __name__ == '__main__':
    main()
