"""Shared simulation parameter source: validation, provenance and MJCF application."""
import copy
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'ros2_ws' / 'src' / 'follow_sim'))

from follow_sim.vehicle_params import (apply_vehicle_xml, load_vehicle_params,
                                       unmeasured_fields, value)

CONFIG = ROOT / 'ros2_ws' / 'src' / 'follow_sim' / 'config' / 'sim_vehicle.json'
CAR_XML = ROOT / 'sim' / 'car.xml'


def params():
    return load_vehicle_params(CONFIG)


def mutated(change):
    data = copy.deepcopy(json.loads(CONFIG.read_text(encoding='utf-8')))
    change(data)
    return data


def test_shipped_config_is_valid_and_keeps_unknown_physics_unmeasured():
    loaded = params()
    assert loaded['robot_model'] == 'mini_mec'
    assert 'uncalibrated' in loaded['fidelity']
    pending = unmeasured_fields(loaded)
    assert {'chassis.mass_kg', 'chassis.inertia_kg_m2', 'tire.sliding_friction',
            'actuator.max_torque_nm', 'actuator.command_latency_s'} <= set(pending)
    assert all(loaded[section][name]['value'] is None
               for section, name in (item.split('.') for item in pending))


def test_geometry_matches_the_factory_calibration_file():
    calibration = json.loads((ROOT / 'config' / 'calibration.json').read_text(encoding='utf-8'))
    loaded = params()
    for name in ('base_front_x_m', 'laser_x_m', 'camera_link_x_m'):
        assert value(loaded, 'geometry', name) == calibration[name]
    assert value(loaded, 'geometry', 'body_half_width_m') == 0.116


def test_contract_matches_the_documented_vehicle_topics():
    contract = params()['contract']
    assert contract['cmd_vel_topic'] == '/cmd_vel'
    assert contract['odometry_topic'] == '/odom'
    assert contract['scan_topic'] == '/scan'
    assert contract['battery_voltage_topic'] == '/PowerVoltage'
    assert contract['image_topic'] == '/camera/color/image_raw'
    assert contract['camera_info_topic'] == '/camera/color/camera_info'
    assert contract['odom_frame_id'] == 'odom_combined'
    assert contract['base_frame_id'] == 'base_footprint'
    assert contract['scan_frame_id'] == 'laser'
    assert value(params(), 'sensors', 'scan_beams') == 540


def test_static_transforms_cover_the_frames_the_sensor_bridge_looks_up():
    edges = {(item['parent'], item['child']) for item in params()['static_transforms']}
    assert ('base_footprint', 'base_link') in edges
    assert ('base_footprint', 'laser') in edges
    assert ('base_footprint', 'camera') in edges
    assert all(item['evidence'] != 'unmeasured' for item in params()['static_transforms'])


def test_apply_vehicle_xml_writes_sourced_geometry_into_the_model():
    loaded = params()
    applied = apply_vehicle_xml(CAR_XML.read_text(encoding='utf-8'), loaded)
    root = ET.fromstring(applied)
    chassis = root.find("./worldbody/body[@name='chassis']")
    shell = chassis.find("./geom[@name='shell']")
    assert float(shell.get('size').split()[1]) == pytest.approx(
        value(loaded, 'geometry', 'body_half_width_m'))
    assert float(chassis.find("./site[@name='front']").get('pos').split()[0]) == pytest.approx(
        value(loaded, 'geometry', 'base_front_x_m'))
    assert float(chassis.find("./site[@name='lidar']").get('pos').split()[0]) == pytest.approx(
        value(loaded, 'geometry', 'laser_x_m'))
    track = value(loaded, 'chassis', 'half_track_m')
    radius = value(loaded, 'chassis', 'wheel_radius_m')
    for name, side in (('wheel_fl', 1), ('wheel_fr', -1), ('wheel_rl', 1), ('wheel_rr', -1)):
        wheel = chassis.find(f"./body[@name='{name}']")
        assert float(wheel.get('pos').split()[1]) == pytest.approx(side * track)
        assert float(wheel.find('./geom').get('size').split()[0]) == pytest.approx(radius)
    # The camera optical centre stays where the model author put it.
    assert float(chassis.find("./camera[@name='eye']").get('pos').split()[0]) == pytest.approx(0.175)


def test_apply_vehicle_xml_accepts_explicit_chassis_overrides_and_rejects_bad_ones():
    loaded = params()
    text = CAR_XML.read_text(encoding='utf-8')
    applied = apply_vehicle_xml(text, loaded, wheel_radius=0.06, half_track=0.2)
    root = ET.fromstring(applied)
    wheel = root.find("./worldbody/body[@name='chassis']/body[@name='wheel_fl']")
    assert float(wheel.get('pos').split()[1]) == pytest.approx(0.2)
    for kwargs in (dict(wheel_radius=0.), dict(half_track=-1.), dict(wheel_radius=math.nan)):
        with pytest.raises(ValueError):
            apply_vehicle_xml(text, loaded, **kwargs)


def test_apply_vehicle_xml_refuses_doctype_declarations():
    with pytest.raises(ValueError):
        apply_vehicle_xml('<!DOCTYPE mujoco [<!ENTITY x "y">]>\n' + CAR_XML.read_text(encoding='utf-8'),
                          params())


def test_apply_vehicle_xml_requires_the_expected_model_parts():
    with pytest.raises(ValueError):
        apply_vehicle_xml('<mujoco><worldbody/></mujoco>', params())


@pytest.mark.parametrize('change,message', (
    (lambda d: d.update(schema_version=2), 'schema'),
    (lambda d: d.update(robot_model='other'), 'mini_mec'),
    (lambda d: d.pop('fidelity'), 'fidelity'),
    (lambda d: d['contract'].pop('scan_topic'), 'contract'),
    (lambda d: d['contract'].update(scan_topic='scan'), 'absolute ROS topic'),
    (lambda d: d['contract'].update(scan_frame_id='a/b'), 'valid ROS frame'),
    (lambda d: d['contract_evidence'].update(scan_topic=''), 'evidence'),
    (lambda d: d['geometry']['base_front_x_m'].update(evidence='measured_once'), 'unknown evidence'),
    (lambda d: d['chassis']['mass_kg'].update(value=3.0), 'unmeasured value'),
    (lambda d: d['chassis']['wheel_radius_m'].update(value=0.0), 'positive'),
    (lambda d: d['chassis']['wheel_radius_m'].update(value=True), 'numeric'),
    (lambda d: d['chassis']['wheel_radius_m'].update(source=None), 'source'),
    (lambda d: d['sensors']['scan_beams'].update(value=540.5), 'integer'),
    (lambda d: d['sensors']['scan_range_min_m'].update(value=60.0), 'below scan_range_max_m'),
    (lambda d: d.pop('tire'), 'tire parameters'),
    (lambda d: d.update(calibration_required=[]), 'calibration_required'),
    (lambda d: d.update(static_transforms={}), 'static_transforms'),
    (lambda d: d['static_transforms'][0].update(parent='base_link'), 'must differ'),
    (lambda d: d['static_transforms'][0].update(evidence='unmeasured'), 'evidence'),
    (lambda d: d['static_transforms'][0].update(x_m=float('nan')), 'finite'),
))
def test_invalid_parameter_files_are_rejected(change, message, tmp_path):
    path = tmp_path / 'sim_vehicle.json'
    path.write_text(json.dumps(mutated(change)), encoding='utf-8')
    with pytest.raises(ValueError) as excinfo:
        load_vehicle_params(path)
    assert message in str(excinfo.value)
