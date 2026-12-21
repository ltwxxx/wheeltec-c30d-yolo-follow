"""TF helpers run without ROS while preserving ROS message shape."""
import sys
import time
import types
import numpy as np
import pytest
from follow_bridges.lab_geometry import project_depth_cloud


class Header:
    def __init__(self):
        self.frame_id = ''
        self.stamp = types.SimpleNamespace(sec=0, nanosec=0)


class Transform:
    def __init__(self):
        self.header = Header()
        self.child_frame_id = ''
        self.transform = types.SimpleNamespace(
            translation=types.SimpleNamespace(x=0., y=0., z=0.),
            rotation=types.SimpleNamespace(x=0., y=0., z=0., w=1.))


class Node:
    def __init__(self, name):
        self.subscriptions = {}
        self.parameters = {
            'color_image_topic': '/camera/color/image_raw',
            'depth_image_topic': '/camera/depth/image_raw',
            'camera_info_topic': '/camera/color/camera_info',
            'scan_topic': '/scan',
            'http_port': 18767,
        }

    def declare_parameter(self, name, default):
        self.parameters[name] = default

    def get_parameter(self, name):
        return types.SimpleNamespace(value=self.parameters[name])

    def create_subscription(self, kind, topic, callback, qos):
        self.subscriptions[topic] = qos


@pytest.fixture
def sensors(monkeypatch):
    class QoS:
        pass
    modules = {
        'rclpy': {},
        'rclpy.node': {'Node': Node},
        'rclpy.qos': {'qos_profile_sensor_data': QoS(), 'QoSProfile': types.SimpleNamespace,
                      'DurabilityPolicy': types.SimpleNamespace(TRANSIENT_LOCAL='transient_local')},
        'rclpy.time': {'Time': object},
        'rclpy.signals': {'SignalHandlerOptions': object},
        'sensor_msgs': {},
        'sensor_msgs.msg': {'CameraInfo': object, 'Image': object, 'LaserScan': object},
        'tf2_msgs': {},
        'tf2_msgs.msg': {'TFMessage': object},
    }
    for name, attributes in modules.items():
        module = types.ModuleType(name)
        module.__dict__.update(attributes)
        monkeypatch.setitem(sys.modules, name, module)
    opencv = types.ModuleType('cv2')
    opencv.setNumThreads = lambda _: None
    monkeypatch.setitem(sys.modules, 'cv2', opencv)
    import follow_bridges.follow_sensors as module
    return module


def transform(parent, child, x=0., y=0., yaw=0.):
    message = Transform()
    message.header.frame_id = parent
    message.child_frame_id = child
    message.transform.translation.x = x
    message.transform.translation.y = y
    message.transform.rotation.z = np.sin(yaw / 2)
    message.transform.rotation.w = np.cos(yaw / 2)
    return message


def translation(value):
    return np.array([value.translation.x, value.translation.y, value.translation.z])


def test_fast_color_stream_counts_unique_stamps_and_uses_native_padded_rows(sensors, monkeypatch):
    node = sensors.Sensors()
    header = Header()
    header.stamp.nanosec = 200
    image = types.SimpleNamespace(header=header, height=2, width=2, step=8,
                                  encoding='rgb8', data=bytes(range(16)))
    node.on_color(image)
    node.on_color(image)
    assert node.color_sequence == 1
    assert not node.depths
    monkeypatch.setattr(sensors.cv2, 'COLOR_RGB2BGR', 1, raising=False)
    monkeypatch.setattr(sensors.cv2, 'IMWRITE_JPEG_QUALITY', 1, raising=False)
    monkeypatch.setattr(sensors.cv2, 'cvtColor', lambda source, _: source, raising=False)
    monkeypatch.setattr(sensors.cv2, 'imencode', lambda ext, pixels, options: (True, pixels), raising=False)
    assert node.next_color_jpeg(None) == (1, 200, bytes(range(6)) + bytes(range(8, 14)))


def test_fullscreen_encodes_native_color_only_for_teleop(sensors, monkeypatch):
    node = sensors.Sensors()
    node.on_camera_info(types.SimpleNamespace(header=Header(), width=640, k=[430., 0., 320.]))
    image = types.SimpleNamespace(header=Header(), height=480, width=640, step=1920,
                                  encoding='rgb8', data=bytes(480 * 1920))
    node.colors.append((10., image))
    calls = []

    def encode(ext, pixels, options):
        calls.append((ext, pixels.shape, options[-1]))
        return True, np.array([1], dtype=np.uint8)

    monkeypatch.setattr(sensors, 'time', types.SimpleNamespace(monotonic=lambda: 10.05))
    monkeypatch.setattr(sensors, 'cv2', types.SimpleNamespace(
        COLOR_RGB2BGR=1, INTER_AREA=1, IMWRITE_JPEG_QUALITY=1, cvtColor=lambda x, _: x,
        resize=lambda x, size, **kw: x[:size[1], :size[0]], imencode=encode))
    node.frame(preview_only=True, native_preview=True)
    node.frame(preview_only=True)
    node.frame(allow_color_only=True, native_preview=True)
    assert calls == [('.jpg', (480, 640, 3), 95),
                     ('.jpg', (240, 320, 3), 50),
                     ('.jpg', (240, 320, 3), 50)]


def test_teleop_preview_uses_fresh_rgb_without_depth_or_lidar_work(sensors, monkeypatch):
    node = sensors.Sensors()
    header = Header()
    header.stamp.nanosec = 321
    image = types.SimpleNamespace(header=header, height=2, width=2, step=6,
                                  encoding='rgb8', data=bytes(range(12)))
    depth = types.SimpleNamespace(header=header, height=2, width=2, step=4,
                                  encoding='16UC1', data=bytes(range(8)), is_bigendian=False)
    node.on_camera_info(types.SimpleNamespace(header=header, width=2, k=[2., 0., 1.]))
    node.colors.append((10., image))
    node.depths.append((10., depth))
    calls = []

    def encode(ext, pixels, options):
        calls.append(ext)
        return True, pixels

    monkeypatch.setattr(sensors, 'time', types.SimpleNamespace(monotonic=lambda: 10.07))
    monkeypatch.setattr(node, 'projected_lidar', lambda *args: calls.append('lidar'))
    monkeypatch.setattr(sensors, 'cv2', types.SimpleNamespace(
        COLOR_RGB2BGR=1, INTER_AREA=1, INTER_NEAREST=0, IMWRITE_JPEG_QUALITY=1, IMWRITE_PNG_COMPRESSION=1,
        cvtColor=lambda x, _: x, resize=lambda x, *a, **kw: x, imencode=encode))
    frame = node.frame(requested_at=10.03, preview_only=True)
    assert frame['request_age'] == pytest.approx(.03)
    assert frame['stamp'] == 321 and frame['color']
    assert node.frame(preview_only=True, after_stamp='321') is None
    assert calls == ['.jpg']
    normal = node.frame(allow_color_only=True)
    assert normal['color'] == frame['color'] and normal['depth']
    assert calls == ['.jpg', '.jpg', '.png', 'lidar']
    node.colors.clear()
    node.colors.append((9., image))
    with pytest.raises(ValueError, match='彩色相机数据超时'):
        node.frame(preview_only=True)


def test_direct_inverse_and_chained_transforms(sensors):
    bridge = sensors.Sensors()
    assert bridge.subscriptions['/tf_static'].durability == 'transient_local'
    bridge.on_transform(types.SimpleNamespace(transforms=[
        transform('odom', 'base_link', .1, .2)]))
    bridge.on_transform_static(types.SimpleNamespace(transforms=[
        transform('base_link', 'camera_frame', 1., 2., np.pi / 2),
        transform('base_link', 'laser_frame', .5, 0.),
    ]))

    direct = bridge.transform_between('base_link', 'camera_frame')
    assert np.allclose(translation(direct), (1., 2., 0.))
    projected = np.array([1., 0., 0.]) @ sensors.rotation_matrix(direct.rotation).T + translation(direct)
    assert np.allclose(projected, (1., 3., 0.), atol=1e-9)

    inverse = bridge.transform_between('camera_frame', 'base_link')
    assert np.allclose(translation(inverse), (-2., 1., 0.), atol=1e-9)

    chained = bridge.transform_between('camera_frame', 'laser_frame')
    chained_point = np.array([1., 0., 0.]) @ sensors.rotation_matrix(chained.rotation).T + translation(chained)
    direct_point = np.array([1., 0., 0.]) @ sensors.rotation_matrix(direct.rotation).T + translation(direct)
    inverse_point = direct_point @ sensors.rotation_matrix(inverse.rotation).T + translation(inverse)
    assert np.allclose(inverse_point, (1., 0., 0.), atol=1e-9)
    expected = (1., 0., 0.) @ sensors.rotation_matrix(inverse.rotation).T
    expected = expected + translation(inverse) + np.array([.5, 0., 0.]) @ sensors.rotation_matrix(inverse.rotation).T
    assert np.allclose(chained_point, expected, atol=1e-9)
    assert bridge.transform_between('camera_frame', 'camera_frame') is not None
    assert bridge.transform_between('missing', 'laser_frame') is None


def test_inverse_180_degree_rotation_is_normalized(sensors):
    value = transform('base_link', 'camera_frame', 1., 2., np.pi)
    value.transform.rotation.z = 1.
    value.transform.rotation.w = 0.
    with np.errstate(invalid='raise'):
        result = sensors.inverse_transform(value.transform)
    assert np.allclose(translation(result), (1., 2., 0.), atol=1e-9)
    assert np.allclose(sensors.rotation_matrix(result.rotation),
                       sensors.rotation_matrix(value.transform.rotation).T, atol=1e-9)


def test_invalid_transform_does_not_hide_other_paths(sensors):
    bridge = sensors.Sensors()
    invalid = transform('base_link', 'camera_frame')
    invalid.transform.rotation.w = 0.
    bridge.on_transform_static(types.SimpleNamespace(transforms=[invalid,
        transform('camera_frame', 'base_link', 1.)]))
    result = bridge.transform_between('base_link', 'camera_frame')
    assert np.allclose(translation(result), (-1., 0., 0.))


def test_invalid_direct_transform_does_not_hide_multihop_path(sensors):
    bridge = sensors.Sensors()
    invalid = transform('base_link', 'camera_frame')
    invalid.transform.rotation.w = 0.
    bridge.on_transform_static(types.SimpleNamespace(transforms=[invalid,
        transform('base_link', 'intermediate', 1.),
        transform('intermediate', 'camera_frame', 2.)]))
    result = bridge.transform_between('base_link', 'camera_frame')
    assert np.allclose(translation(result), (3., 0., 0.))


def test_invalid_inverse_transform_does_not_hide_other_paths(sensors):
    bridge = sensors.Sensors()
    invalid = transform('camera_frame', 'base_link')
    invalid.transform.rotation.w = 0.
    bridge.on_transform_static(types.SimpleNamespace(transforms=[invalid,
        transform('base_link', 'intermediate', 1.),
        transform('intermediate', 'camera_frame', 2.)]))
    result = bridge.transform_between('base_link', 'camera_frame')
    assert np.allclose(translation(result), (3., 0., 0.))


def test_clearance_is_a_single_body_scan_without_camera_or_slam(sensors, monkeypatch):
    bridge = sensors.Sensors()
    assert bridge.subscriptions['/tf'] is sensors.qos_profile_sensor_data
    clock = types.SimpleNamespace(nanoseconds=41)
    bridge.get_clock = lambda: types.SimpleNamespace(now=lambda: clock)
    assert bridge.clearance() == dict(stamp=None, scan_age=None, sectors=None)
    message = types.SimpleNamespace(header=Header(), angle_min=0., angle_increment=np.pi / 180,
                                    range_min=.1, range_max=12., ranges=[1.] * 360)
    message.header.stamp.nanosec = 40
    monkeypatch.setattr(bridge, 'transform_between', lambda *_: Transform().transform)
    monkeypatch.setattr(sensors.time, 'monotonic', lambda: 10.)
    bridge.on_scan(message)
    monkeypatch.setattr(sensors.time, 'monotonic', lambda: 10.125)
    bridge.on_scan(message)
    packet = bridge.clearance()
    assert packet['stamp'] == 40 and packet['scan_age'] == .125
    assert packet['sectors']['front']['clearance_m'] == .8
    assert 'ranges' not in packet and not bridge.colors
    clock.nanoseconds = 300_000_040
    assert bridge.clearance()['scan_age'] == pytest.approx(.30)
    clock.nanoseconds = 0
    assert bridge.clearance()['scan_age'] is None
    clock.nanoseconds = 41
    monkeypatch.setattr(bridge, 'transform_between', lambda *_: None)
    header = Header()
    header.stamp.nanosec = 41
    bridge.on_scan(types.SimpleNamespace(**{**vars(message), 'header': header}))
    assert bridge.clearance() == dict(stamp=41, scan_age=0., sectors=None)


def test_scan_status_returns_native_scan_geometry_without_nonfinite_json_values(sensors):
    bridge = sensors.Sensors()
    message = types.SimpleNamespace(
        header=types.SimpleNamespace(
            frame_id='laser',
            stamp=types.SimpleNamespace(sec=12, nanosec=34),
        ),
        angle_min=-1.0,
        angle_increment=0.5,
        range_min=0.15,
        range_max=12.0,
        ranges=[1.0, float('inf'), float('nan')],
    )
    bridge.scan = (time.monotonic(), 1.0, message)

    result = bridge.scan_status()

    assert result['stamp'] == 12_000_000_034
    assert result['frame_id'] == 'laser'
    assert result['angle_min'] == -1.0
    assert result['angle_increment'] == 0.5
    assert result['ranges'] == [1.0, None, None]
    assert result['mapping'] is None

    base = transform('map', 'base_footprint', 2., 3., np.pi / 2)
    base.header.stamp.sec = 12
    bridge.on_transform(types.SimpleNamespace(transforms=[base]))
    bridge.on_transform_static(types.SimpleNamespace(transforms=[
        transform('base_footprint', 'laser', .15, 0.)
    ]))
    mapping = bridge.scan_status()['mapping']
    assert np.allclose(mapping['pose'], [2., 3., np.pi / 2])
    assert np.allclose(mapping['laser_xy'], [2., 3.15])
    assert np.allclose(mapping['axes'], [[0., -1.], [1., 0.]])
    message.header.stamp.sec = 13
    assert bridge.scan_status()['mapping'] is None


def test_depth_samples_are_projected_into_map_frame_with_rgb():
    depth = np.array([[1000, 0], [2000, 1000]], dtype=np.uint16)
    rgb = np.array([
        [[255, 0, 0], [0, 255, 0]],
        [[0, 0, 255], [20, 40, 60]],
    ], dtype=np.uint8)

    points = project_depth_cloud(
        depth, rgb, 1, 1, 0, 0, np.eye(3), np.array([1, 2, 3]), stride=1)

    assert np.allclose(points[:, :3], [[1, 2, 4], [1, 4, 5], [2, 3, 4]])
    assert np.array_equal(points[:, 3:], [[255, 0, 0], [0, 0, 255], [20, 40, 60]])


def test_dynamic_transform_freshness_can_be_enforced_for_mapping(sensors):
    bridge = sensors.Sensors()
    value = transform('map', 'odom', 1.0, 2.0)
    bridge.on_transform(types.SimpleNamespace(transforms=[value]))
    bridge.transform_received[('map', 'odom')] = time.monotonic() - 2.0

    assert bridge.transform_between('map', 'odom', max_age_s=1.0) is None


def test_mapping_transform_rejects_a_pose_from_a_different_sensor_time(sensors):
    bridge = sensors.Sensors()
    value = transform('map', 'odom', 1.0, 2.0)
    value.header.stamp.sec = 10
    bridge.on_transform(types.SimpleNamespace(transforms=[value]))

    assert bridge.transform_between(
        'map', 'odom', sample_stamp_ns=12_000_000_000, max_stamp_gap_s=0.1) is None
