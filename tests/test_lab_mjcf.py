import xml.etree.ElementTree as ET

import numpy as np
import pytest

from lab_mjcf import export_mjcf, model_from_grid


def test_occupied_grid_becomes_world_aligned_box_geometry():
    cells = np.full((4, 5), -1, dtype=np.int8)
    cells[1:3, 1:4] = 100

    model = model_from_grid(cells, 0.05, [1.0, -2.0, 0.0])

    assert model['wall_count'] == 1
    assert model['occupied_cells'] == 6
    segment = model['segments'][0]
    assert segment == {'x': 1.125, 'y': -1.9, 'width': 0.15, 'depth': 0.1, 'height': 2.5}
    assert model['bounds'] == {
        'min_x': 1.0, 'min_y': -2.0, 'max_x': 1.25, 'max_y': -1.8,
        'width': 0.25, 'height': 0.2,
    }


def test_export_is_valid_self_contained_mjcf():
    cells = np.zeros((3, 4), dtype=np.int8)
    cells[1, 1:3] = 100

    result = export_mjcf(cells, 0.05, [-0.1, 0.2, 0.0], wall_height=2.8, wall_thickness=0.1)
    root = ET.fromstring(result['xml'])
    geoms = root.findall('./worldbody/geom')

    assert root.tag == 'mujoco'
    assert root.attrib['model'] == 'lab_environment'
    assert [geom.attrib['name'] for geom in geoms] == ['floor', 'slam_wall_00001']
    assert geoms[1].attrib['pos'] == '0 0.275 1.4'
    assert result['wall_count'] == 1


def test_export_adds_rgbd_samples_as_visual_only_geometries():
    cells = np.zeros((2, 2), dtype=np.int8)
    cells[0, 0] = 100

    result = export_mjcf(
        cells, 0.05, [0.0, 0.0, 0.0],
        cloud_points=[[1.25, -0.5, 1.1, 255, 64, 0]],
    )
    root = ET.fromstring(result['xml'])
    point = root.find('./worldbody/geom[@name="rgbd_point_00001"]')

    assert result['cloud_count'] == 1
    assert point.attrib['pos'] == '1.25 -0.5 1.1'
    assert point.attrib['rgba'] == '1 0.251 0 0.9'
    assert point.attrib['contype'] == point.attrib['conaffinity'] == '0'


def test_export_rejects_malformed_rgbd_samples():
    cells = np.zeros((2, 2), dtype=np.int8)
    cells[0, 0] = 100

    with pytest.raises(ValueError, match='三维点云颜色无效'):
        export_mjcf(cells, 0.05, [0.0, 0.0, 0.0], cloud_points=[[0, 0, 1, 256, 0, 0]])


def test_export_bounds_the_rgbd_visual_sample_count():
    cells = np.zeros((2, 2), dtype=np.int8)
    cells[0, 0] = 100
    points = [[0.0, 0.0, 1.0, 10, 20, 30]] * 8001

    with pytest.raises(ValueError, match='最多支持 8000 个采样体素'):
        export_mjcf(cells, 0.05, [0.0, 0.0, 0.0], cloud_points=points)


@pytest.mark.parametrize('cells', [np.zeros((2, 3), dtype=np.int8), np.full((2, 3), -1, dtype=np.int8)])
def test_export_requires_known_occupied_cells(cells):
    with pytest.raises(ValueError, match='没有已确认的障碍格'):
        export_mjcf(cells, 0.05, [0.0, 0.0, 0.0])


def test_export_rejects_unsupported_height_and_rotated_maps():
    cells = np.zeros((2, 2), dtype=np.int8)
    cells[0, 0] = 100

    with pytest.raises(ValueError, match='墙高范围无效'):
        export_mjcf(cells, 0.05, [0.0, 0.0, 0.0], wall_height=0.1)
    with pytest.raises(ValueError, match='不支持旋转地图'):
        export_mjcf(cells, 0.05, [0.0, 0.0, 0.02])
