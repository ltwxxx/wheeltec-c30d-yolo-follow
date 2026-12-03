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
    parser.parse_args()
    status = read(18769, 'status')
    mark = status['start_status']
    sectors = status['passage']['sectors'] or {}
    for side in ('front', 'left', 'right', 'rear'):
        sector = sectors.get(side) or {}
        clearance = sector.get('clearance_m')
        if sector.get('covered_bins') != 18 or clearance is None or clearance < (.65 if side == 'front' else .35):
            raise SystemExit('Insufficient clearance for a supervised ground test')
    start_pose = read(18768, 'health')['odometry']['pose']
    with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as local:
        local.settimeout(1)
        local.connect('\0wheeltec-brake-' + str(os.getuid()) + '-' + mark[0])
        local.send(json.dumps(dict(op='supervised-forward-stop', start_status=mark)).encode())
        reply = json.loads(local.recv(1024))
        if not reply.get('started'):
            raise SystemExit(reply.get('error', 'Trial rejected'))

    # The robot owns the pulse deadline independently of this read-only recorder.
    start = time.monotonic()
    commands, odometry = {}, {}
    quiet_since = None
    while time.monotonic() - start < 2:
        h = read(18768, 'health')
        cmd, odo = h['sent'], h['odometry']
        commands[cmd['at']] = cmd['forward_mps']
        odometry[odo['at']] = odo['forward_mps']
        quiet = (not h['active'] and not cmd['forward_mps'] and not cmd['turn_rad_s']
                 and odo['age_s'] < .15 and abs(odo['forward_mps']) < .008 and abs(odo['turn_rad_s']) < .02)
        if quiet and time.monotonic() - start > .45:
            if quiet_since is None:
                quiet_since = odo['at']
            if odo['at'] - quiet_since >= .5:
                break
        else:
            quiet_since = None
        time.sleep(.01)
    else:
        raise SystemExit('Stationary chassis feedback could not be verified')
    print(json.dumps(dict(peak_sent_mps=max(commands.values()), distinct_odom_samples=len(odometry),
                          peak_odom_mps=max(map(abs, odometry.values())),
                          odom_travel_mm=round(1000*math.dist(start_pose[:2], odo['pose'][:2]), 1),
                          final_forward_mps=cmd['forward_mps'], final_turn_rad_s=cmd['turn_rad_s'])))


if __name__ == '__main__':
    main()
