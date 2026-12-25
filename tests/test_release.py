"""Check real checkout and extracted-release resources without connecting to a robot."""
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys
import tarfile
import xml.etree.ElementTree as ET

from runtime_paths import RESOURCE_ROOT, TEMPLATES_DIR, config_path

ROOT = Path(__file__).resolve().parents[1]


def test_ros_sensor_bridge_copies_stay_in_sync():
    for name in ('follow_sensors.py', 'follow_actuator.py', 'lab_geometry.py', 'follow_settings.py'):
        source = ROOT / 'src/follow_bridges' / name
        active = ROOT / 'ros2_ws/src/follow_bridges/follow_bridges' / name
        assert source.read_bytes() == active.read_bytes()


def test_checkout_resources_and_model_checksum():
    from follow_bridges.runtime_paths import config_path as bridge_config_path
    assert RESOURCE_ROOT == ROOT
    assert bridge_config_path('follow_settings.json') == config_path('follow_settings.json')
    assert config_path('follow_settings.json').is_file()
    assert config_path('botsort_reid.yaml').is_file()
    assert (TEMPLATES_DIR / 'follow.html').is_file()
    metadata = json.loads((ROOT / 'models/osnet_x0_25.json').read_text())
    assert hashlib.sha256((ROOT / 'models/osnet_x0_25.onnx').read_bytes()).hexdigest() == metadata['onnx_sha256']
    assert hashlib.sha256((ROOT / 'models/osnet_export_source.py').read_bytes()).hexdigest() == metadata['source_sha256']
    floor_model = ROOT / 'models/yolo26n-crumpled-paper'
    metadata = json.loads((floor_model / 'model.json').read_text())
    for file, key in [('best.pt', 'checkpoint_sha256'), ('best.onnx', 'onnx_sha256')]:
        assert hashlib.sha256((floor_model / file).read_bytes()).hexdigest() == metadata[key]
    gpu = metadata['gpu_tracking_export']
    assert hashlib.sha256((floor_model / gpu['file']).read_bytes()).hexdigest() == gpu['sha256']


def test_release_checksums_and_standalone_runtime(tmp_path):
    spec = importlib.util.spec_from_file_location('build_release', ROOT / 'ops/build_release.py')
    builder = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(builder)
    first = builder.build_release(tmp_path / 'first')
    second = builder.build_release(tmp_path / 'second')
    assert first.read_bytes() == second.read_bytes()
    runtime = tmp_path / 'runtime'
    runtime.mkdir()
    with tarfile.open(first, 'r:gz') as archive:
        members = archive.getmembers()
        assert all(member.isfile() and not Path(member.name).is_absolute() and '..' not in Path(member.name).parts
                   for member in members)
        for member in members:
            target = runtime / member.name
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(archive.extractfile(member).read())
    assert (runtime / 'lab_mjcf.py').is_file()
    for name in ('lab_nav.py', 'lab_exploration.py', 'lab_mission.py', 'teleop_recording.py'):
        assert (runtime / name).is_file()
    assert (runtime / 'templates/lab_mapper.html').is_file()
    assert (runtime / 'follow_bridges/lab_geometry.py').is_file()
    assert (runtime / 'ops/prepare_wheeltec_ekf.py').is_file()
    assert 'ops/prepare_wheeltec_ekf.py' in (runtime / 'ops/deploy-on-robot.sh').read_text(encoding='utf-8')
    camera_profile = 'wheeltec-camera-fastdds.xml'
    profile = ET.parse(runtime / camera_profile)
    assert int(profile.findtext('.//{*}segment_size')) >= 640 * 480 * 3
    boot = (runtime / 'ops/robot-follow-boot.sh').read_text(encoding='utf-8')
    assert f'FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/{camera_profile}' in boot
    assert 'color_width:=640 color_height:=480 color_fps:=30' in boot
    assert 'depth_width:=640 depth_height:=480 depth_fps:=30' in boot
    assert camera_profile in (runtime / 'ops/deploy-on-robot.sh').read_text(encoding='utf-8')
    assert 'lab_nav.py' in boot and 'lab_nav.py' in (runtime / 'ops/deploy-on-robot.sh').read_text(encoding='utf-8')
    for line in (runtime / 'SHA256SUMS').read_text().splitlines():
        digest, name = line.split('  ', 1)
        assert hashlib.sha256((runtime / name).read_bytes()).hexdigest() == digest
    # Exercise the standalone deployment from an unrelated current directory.
    # The fake detector prevents any model load; importing the viewer starts no control loop.
    code = '''
import json, os, sys, types
from pathlib import Path
sys.path.insert(0, sys.argv[1])
os.environ['WHEELTEC_EDGE_MODEL'] = 'stub'
detector = types.ModuleType('edge_detector')
detector.Detector = object
sys.modules['edge_detector'] = detector
from follow_settings import SETTINGS
from runtime_paths import RESOURCE_ROOT, config_path
from camera_viewer import app
root = Path(sys.argv[1])
assert RESOURCE_ROOT == root
assert config_path('follow_settings.json') == root / 'follow_settings.json'
assert SETTINGS.camera_to_front_m == json.loads((root / 'follow_settings.json').read_text())['camera_to_front_m']
from follow_bridges.follow_settings import SETTINGS as BRIDGE_SETTINGS
assert SETTINGS.teleop_low_voltage_protection is BRIDGE_SETTINGS.teleop_low_voltage_protection is False
assert SETTINGS.teleop_max_turn_rad_s == BRIDGE_SETTINGS.teleop_max_turn_rad_s == 1.
assert SETTINGS.teleop_max_spin_rad_s == BRIDGE_SETTINGS.teleop_max_spin_rad_s == 1.8
assert SETTINGS.braking_verified is BRIDGE_SETTINGS.braking_verified is False
assert (root / SETTINGS.reid_model).is_file()
model = root / 'models/yolo26n-crumpled-paper'
assert (model / 'best.onnx').is_file() and (model / 'model.json').is_file()
response = app.test_client().get('/')
assert response.status_code == 200
assert 'html' in response.get_data(as_text=True).lower()
assert b'href="/lab"' in response.data
assert b'id="model-pause"' in response.data and b'id="model-resume"' in response.data
assert b'http://127.0.0.1:8771/models/' in response.data
assert not (root / 'model_power.py').exists()  # Only Ubuntu-F manages the GPU.
lab = app.test_client().get('/lab')
assert lab.status_code == 200
assert 'MuJoCo MJCF' in lab.get_data(as_text=True)
assert 'AI 补图演练' in lab.get_data(as_text=True)
assert 'start_gap_m' in lab.get_data(as_text=True)
assert '画面提示' in lab.get_data(as_text=True)
assert b'id="auto-clearance"' in response.data
assert '雷达避障' in response.get_data(as_text=True)
assert app.test_client().get('/status').json['passage']['obstacle_source'] == 'lidar'
from multimodal import Passage
from room_grid import BODY_RADIUS_M
from follow_settings import TRIAL_BODY_CLEARANCE_M
from follow_bridges.follow_settings import TRIAL_BODY_CLEARANCE_M as ROS_TRIAL_CLEARANCE
from follow_bridges.lidar_geometry import sector_clearances
from types import SimpleNamespace as Obj
tf = Obj(rotation=Obj(x=0., y=0., z=0., w=1.), translation=Obj(x=0., y=0., z=0.))
scan = Obj(ranges=[.25], angle_min=0., angle_increment=.01, range_min=.02, range_max=12.)
gap = sector_clearances(scan, tf)['front']['clearance_m']
assert gap == Passage().status(1.)['auto_clearance_m'] == .05
assert TRIAL_BODY_CLEARANCE_M == ROS_TRIAL_CLEARANCE == gap
assert app.test_client().get('/status').json['lab_mission']['trial_clearance_m'] == gap
assert b'id="xp-rehearse"' in lab.data and b'id="xp-drive" disabled' in lab.data
assert BODY_RADIUS_M + gap == .25
assert b'http://127.0.0.1:8771/plan' in lab.data
assert b'id="object-detect"' in response.data
assert b'href="/teleop"' in response.data
teleop = app.test_client().get('/teleop').data
assert b'id="record"' in teleop and b'/teleop/recording/' in teleop
assert app.test_client().get('/teleop/state').json['recording']['phase'] == 'idle'
assert b'data-key="KeyW"' in teleop and b'/teleop/frames?fps=30' in teleop
assert b'http://127.0.0.1:8770/' in response.data and b'/camera/color.mjpg' in response.data
assert not (model / 'paper-gpu-512x384.onnx').exists()
print('standalone runtime resources loaded')
'''
    env = dict(os.environ)
    env.pop('PYTHONPATH', None)
    env.pop('WHEELTEC_FOLLOW_CONFIG', None)
    result = subprocess.run([sys.executable, '-B', '-c', code, str(runtime)],
                            cwd=tmp_path, env=env, capture_output=True, text=True, timeout=30)
    assert result.returncode == 0, result.stdout + result.stderr
