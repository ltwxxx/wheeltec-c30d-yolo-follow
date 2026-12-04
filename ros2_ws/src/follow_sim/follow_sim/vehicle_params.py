"""Validated vehicle parameters shared by the MuJoCo and kinematic SIL nodes."""
from __future__ import annotations

import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

EVIDENCE = {
    'factory_model',
    'observed_read_only',
    'simulation_assumption',
    'teaching_placeholder',
    'unmeasured',
}
POSITIVE = {
    ('geometry', 'base_front_x_m'),
    ('geometry', 'laser_x_m'),
    ('geometry', 'camera_link_x_m'),
    ('geometry', 'body_half_width_m'),
    ('chassis', 'wheel_radius_m'),
    ('chassis', 'half_track_m'),
    ('sensors', 'scan_beams'),
    ('sensors', 'scan_range_min_m'),
    ('sensors', 'scan_range_max_m'),
    ('sensors', 'battery_voltage_v'),
}
WHEELS = {
    'wheel_fl': 1.0,
    'wheel_fr': -1.0,
    'wheel_rl': 1.0,
    'wheel_rr': -1.0,
}


def default_config_path():
    """Installed share copy first, then the source tree copy."""
    try:
        from ament_index_python.packages import get_package_share_directory
        candidate = Path(get_package_share_directory('follow_sim')) / 'config' / 'sim_vehicle.json'
    except Exception:
        candidate = None
    if candidate is not None and candidate.is_file():
        return candidate
    for parent in Path(__file__).resolve().parents:
        candidate = parent / 'config' / 'sim_vehicle.json'
        if candidate.is_file():
            return candidate
    raise FileNotFoundError('sim_vehicle.json not found; pass vehicle_config explicitly')


def load_vehicle_params(path):
    path = Path(path)
    params = json.loads(path.read_text(encoding='utf-8'))
    if params.get('schema_version') != 1:
        raise ValueError('Unsupported vehicle parameter schema')
    if params.get('robot_model') != 'mini_mec':
        raise ValueError('Vehicle parameters are only defined for mini_mec')
    if not params.get('fidelity'):
        raise ValueError('Vehicle fidelity statement is required')

    contract = params.get('contract')
    evidence = params.get('contract_evidence')
    if not isinstance(contract, dict) or not isinstance(evidence, dict):
        raise ValueError('Vehicle contract and evidence are required')
    if set(contract) != set(evidence):
        raise ValueError('Every contract field needs evidence')
    for name, entry in contract.items():
        if name.endswith('_topic'):
            if not isinstance(entry, str) or not entry.startswith('/'):
                raise ValueError(f'{name} must be an absolute ROS topic')
        elif not isinstance(entry, str) or not entry or '/' in entry:
            raise ValueError(f'{name} must be a valid ROS frame')
        if not isinstance(evidence[name], str) or not evidence[name]:
            raise ValueError(f'{name} evidence is required')

    for section in ('geometry', 'chassis', 'tire', 'actuator', 'sensors'):
        fields = params.get(section)
        if not isinstance(fields, dict) or not fields:
            raise ValueError(f'{section} parameters are required')
        for name, field in fields.items():
            _validate_field(section, name, field)
    if value(params, 'sensors', 'scan_range_min_m') >= value(params, 'sensors', 'scan_range_max_m'):
        raise ValueError('sensors.scan_range_min_m must be below scan_range_max_m')
    _validate_static_transforms(params.get('static_transforms'))

    required = params.get('calibration_required')
    if not isinstance(required, list) or not required or not all(
            isinstance(item, str) and item for item in required):
        raise ValueError('calibration_required must list pending measurements')
    return params


def _validate_static_transforms(items):
    if not isinstance(items, list):
        raise ValueError('static_transforms must be a list')
    for item in items:
        if not isinstance(item, dict):
            raise ValueError('static transform must be an object')
        parent, child = item.get('parent'), item.get('child')
        for frame in (parent, child):
            if not isinstance(frame, str) or not frame or '/' in frame:
                raise ValueError('static transform frames must be valid ROS frames')
        if parent == child:
            raise ValueError('static transform parent and child must differ')
        if item.get('evidence') not in EVIDENCE or item['evidence'] == 'unmeasured':
            raise ValueError('static transform needs measured or assumed evidence')
        if not isinstance(item.get('source'), str) or not item['source']:
            raise ValueError('static transform needs a source')
        offset = item.get('x_m')
        if isinstance(offset, bool) or not isinstance(offset, (int, float)) \
                or not math.isfinite(offset):
            raise ValueError('static transform x_m must be a finite number')


def _validate_field(section, name, field):
    label = f'{section}.{name}'
    if not isinstance(field, dict):
        raise ValueError(f'{label} must be an object')
    evidence = field.get('evidence')
    if evidence not in EVIDENCE:
        raise ValueError(f'{label} has unknown evidence')
    number = field.get('value')
    if evidence == 'unmeasured':
        if number is not None or field.get('source') is not None:
            raise ValueError(f'{label} must not invent an unmeasured value')
        return
    if not isinstance(field.get('source'), str) or not field['source']:
        raise ValueError(f'{label} needs a source')
    if isinstance(number, bool) or not isinstance(number, (int, float)):
        raise ValueError(f'{label} must be numeric')
    if not math.isfinite(number):
        raise ValueError(f'{label} must be finite')
    if (section, name) in POSITIVE and number <= 0:
        raise ValueError(f'{label} must be positive')
    if name == 'scan_beams' and int(number) != number:
        raise ValueError(f'{label} must be an integer')


def value(params, section, name):
    return params[section][name]['value']


def unmeasured_fields(params):
    return [f'{section}.{name}' for section in ('geometry', 'chassis', 'tire', 'actuator', 'sensors')
            for name, field in params[section].items()
            if field['evidence'] == 'unmeasured']


def apply_vehicle_xml(xml, params, *, wheel_radius=None, half_track=None):
    """Apply sourced geometry and explicit teaching placeholders to an MJCF document."""
    if '<!DOCTYPE' in xml.upper():
        raise ValueError('Vehicle model must not declare a DTD')
    parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    root = ET.fromstring(xml, parser=parser)
    chassis = root.find("./worldbody/body[@name='chassis']")
    if chassis is None:
        raise ValueError('Model must contain chassis body')

    shell = chassis.find("./geom[@name='shell']")
    front = chassis.find("./site[@name='front']")
    lidar = chassis.find("./site[@name='lidar']")
    if shell is None or front is None or lidar is None:
        raise ValueError('Model must contain shell geom, front site and lidar site')

    _set_vector(shell, 'size', 1, value(params, 'geometry', 'body_half_width_m'))
    _set_vector(front, 'pos', 0, value(params, 'geometry', 'base_front_x_m'))
    _set_vector(lidar, 'pos', 0, value(params, 'geometry', 'laser_x_m'))

    radius = value(params, 'chassis', 'wheel_radius_m') if wheel_radius is None else wheel_radius
    track = value(params, 'chassis', 'half_track_m') if half_track is None else half_track
    if not math.isfinite(radius) or radius <= 0 or not math.isfinite(track) or track <= 0:
        raise ValueError('Wheel radius and half track must be finite and positive')

    for name, side in WHEELS.items():
        wheel = chassis.find(f"./body[@name='{name}']")
        if wheel is None:
            raise ValueError(f'Model must contain {name}')
        _set_vector(wheel, 'pos', 1, side * track)
        tyre = next((geom for geom in wheel.findall('geom')
                     if geom.get('contype', '1') != '0' or geom.get('conaffinity', '1') != '0'),
                    None)
        if tyre is None:
            raise ValueError(f'{name} must contain a collision geom')
        _set_vector(tyre, 'size', 0, radius)
    return ET.tostring(root, encoding='unicode')


def _set_vector(element, attribute, index, value):
    values = element.get(attribute, '').split()
    if index >= len(values):
        raise ValueError(f'{element.get("name", element.tag)} lacks {attribute}[{index}]')
    values[index] = repr(float(value))
    element.set(attribute, ' '.join(values))
