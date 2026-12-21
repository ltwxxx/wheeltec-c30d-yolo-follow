"""Prepare a separate ROS 2 Humble EKF profile for the stock C30D mini_mec.

Run in the vehicle ROS environment. No running node or vendor file is changed.
"""
import argparse
from copy import deepcopy
from pathlib import Path


def wheel_profile(document):
    """Keep the original velocity model and TF tree, excluding the biased raw IMU."""
    profile = deepcopy(document)
    params = profile.get('ekf_filter_node', {}).get('ros__parameters', {})
    expected = {
        'two_d_mode': True, 'publish_tf': True,
        'world_frame': 'odom_combined', 'odom_frame': 'odom_combined',
        'base_link_frame': 'base_footprint', 'odom0': 'odom', 'imu0': '/imu/data_raw',
        'odom0_config': [i in (6, 7, 11) for i in range(15)],
        'imu0_config': [i in (5, 11) for i in range(15)],
    }
    if (any(params.get(k) != v for k, v in expected.items())
            or any(k in params for k in ('imu1', 'odom1', 'pose0', 'twist0', 'initial_state'))):
        raise ValueError('Unexpected sensor configuration or saved initial pose, review before changing')
    # This IMU orientation is integrated from the very same drifting gyro.
    # Keeping just its rate also drifted in the stationary A/B trial.
    for key in list(params):
        if key == 'imu0' or key.startswith('imu0_'):
            del params[key]
    return profile


def main():
    import yaml  # Provided by the ROS distribution.

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    profile = wheel_profile(yaml.safe_load(args.source.read_text(encoding='utf-8')))
    with args.output.open('x', encoding='utf-8', newline='\n') as output:
        yaml.safe_dump(profile, output, sort_keys=False)


if __name__ == '__main__':
    main()
