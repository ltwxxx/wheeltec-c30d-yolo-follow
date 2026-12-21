import importlib.util
from pathlib import Path

import pytest


path = Path(__file__).resolve().parents[1] / 'ops' / 'prepare_wheeltec_ekf.py'
spec = importlib.util.spec_from_file_location('prepare_wheeltec_ekf', path)
ekf = importlib.util.module_from_spec(spec)
spec.loader.exec_module(ekf)


def stock():
    return dict(two_d_mode=True, publish_tf=True, world_frame='odom_combined',
                odom_frame='odom_combined', base_link_frame='base_footprint',
                odom0='odom', odom0_config=[i in (6, 7, 11) for i in range(15)],
                imu0='/imu/data_raw', imu0_config=[i in (5, 11) for i in range(15)],
                imu0_relative=True, frequency=10.)


def test_yaw_fix_preserves_wheel_motion_and_tf_without_modifying_factory_profile():
    params = stock()
    output = ekf.wheel_profile({'ekf_filter_node': {'ros__parameters': params}})
    result = output['ekf_filter_node']['ros__parameters']
    assert params == stock()
    assert result == {k: v for k, v in params.items() if not k.startswith('imu0')}
    assert result['odom0_config'][11] and result['publish_tf']


@pytest.mark.parametrize('override', [
    {'initial_state': [0.] * 15}, {'imu0': '/imu/calibrated'}, {'imu1': '/second'},
    {'odom0_config': [False] * 15}, {'world_frame': 'map'}, {'publish_tf': False},
])
def test_yaw_fix_requires_known_wheel_and_imu_layout(override):
    with pytest.raises(ValueError):
        ekf.wheel_profile({'ekf_filter_node': {'ros__parameters': dict(stock(), **override)}})
