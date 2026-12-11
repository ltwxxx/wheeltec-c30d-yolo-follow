"""Convert a planar SLAM occupancy grid into a simple MuJoCo environment."""

import math
import xml.etree.ElementTree as ET

import numpy as np


MAX_GRID_DIMENSION = 1000
MAX_WALL_SEGMENTS = 6000
MAX_CLOUD_POINTS = 8000


def _validated_grid(cells, resolution, origin):
    grid = np.asarray(cells)
    if grid.ndim != 2 or not grid.size or grid.size > 4_000_000:
        raise ValueError('地图尺寸无效')
    if type(resolution) not in (int, float) or not math.isfinite(resolution) or not 0.01 <= resolution <= 0.2:
        raise ValueError('地图分辨率无效')
    if not isinstance(origin, (list, tuple)) or len(origin) != 3:
        raise ValueError('地图原点无效')
    if any(type(value) not in (int, float) or not math.isfinite(value) for value in origin):
        raise ValueError('地图原点无效')
    if abs(origin[2]) > 0.001:
        raise ValueError('MuJoCo 导出暂不支持旋转地图')
    return grid.astype(np.int16, copy=False), float(resolution), tuple(float(value) for value in origin)


def _row_runs(row):
    padded = np.empty(len(row) + 2, dtype=bool)
    padded[0] = padded[-1] = False
    padded[1:-1] = row
    changes = np.flatnonzero(padded[1:] != padded[:-1])
    return [(int(start), int(end)) for start, end in changes.reshape(-1, 2)]


def _rectangles(mask, limit=None):
    """Merge identical horizontal occupied runs across neighboring rows."""
    active = {}
    completed = []
    for y, row in enumerate(mask):
        runs = _row_runs(row)
        current = {run: active.get(run, y) for run in runs}
        for run, start_y in active.items():
            if run not in current:
                completed.append((run[0], start_y, run[1], y))
        if limit is not None and len(completed) + len(current) > limit:
            return None
        active = current
    height = mask.shape[0]
    for run, start_y in active.items():
        completed.append((run[0], start_y, run[1], height))
    return completed


def model_from_grid(cells, resolution, origin, wall_height=2.5, wall_thickness=0.08):
    """Return axis-aligned box geometry by extruding occupied SLAM cells."""
    grid, resolution, origin = _validated_grid(cells, resolution, origin)
    for value, lower, upper, name in (
        (wall_height, 0.5, 8.0, '墙高'),
        (wall_thickness, 0.03, 0.5, '墙厚'),
    ):
        if type(value) not in (int, float) or not math.isfinite(value) or not lower <= value <= upper:
            raise ValueError(f'{name}范围无效')

    occupied = grid >= 50
    if not occupied.any():
        raise ValueError('地图里没有已确认的障碍格，无法生成环境')

    factor = max(1, math.ceil(max(occupied.shape) / MAX_GRID_DIMENSION))
    while True:
        height, width = occupied.shape
        reduced_height = math.ceil(height / factor)
        reduced_width = math.ceil(width / factor)
        padded = np.zeros((reduced_height * factor, reduced_width * factor), dtype=bool)
        padded[:height, :width] = occupied
        reduced = padded.reshape(reduced_height, factor, reduced_width, factor).any(axis=(1, 3))
        rectangles = _rectangles(reduced, MAX_WALL_SEGMENTS)
        if rectangles is not None:
            break
        factor *= 2

    ox, oy, _ = origin
    segments = []
    for x0, y0, x1, y1 in rectangles:
        left = min(x0 * factor, width) * resolution + ox
        right = min(x1 * factor, width) * resolution + ox
        bottom = min(y0 * factor, height) * resolution + oy
        top = min(y1 * factor, height) * resolution + oy
        segment_width = right - left
        segment_depth = max(top - bottom, wall_thickness)
        if segment_width <= 0:
            continue
        segments.append({
            'x': round((left + right) / 2, 5),
            'y': round((bottom + top) / 2, 5),
            'width': round(segment_width, 5),
            'depth': round(segment_depth, 5),
            'height': float(wall_height),
        })
    if not segments:
        raise ValueError('地图里没有可导出的障碍格')

    map_width = width * resolution
    map_height = height * resolution
    return {
        'segments': segments,
        'wall_count': len(segments),
        'occupied_cells': int(occupied.sum()),
        'source_resolution': resolution,
        'model_resolution': round(resolution * factor, 6),
        'origin': [ox, oy, origin[2]],
        'bounds': {
            'min_x': ox,
            'min_y': oy,
            'max_x': ox + map_width,
            'max_y': oy + map_height,
            'width': map_width,
            'height': map_height,
        },
        'wall_height': float(wall_height),
        'wall_thickness': float(wall_thickness),
    }


def _validated_cloud(points):
    if points is None:
        return []
    if not isinstance(points, list) or len(points) > MAX_CLOUD_POINTS:
        raise ValueError(f'三维点云最多支持 {MAX_CLOUD_POINTS} 个采样体素')
    result = []
    for point in points:
        if not isinstance(point, (list, tuple)) or len(point) != 6:
            raise ValueError('三维点云格式无效')
        if any(type(value) not in (int, float) or not math.isfinite(value) for value in point[:3]):
            raise ValueError('三维点云坐标无效')
        if any(abs(value) > 500 for value in point[:3]):
            raise ValueError('三维点云坐标超出范围')
        if any(type(value) is not int or not 0 <= value <= 255 for value in point[3:]):
            raise ValueError('三维点云颜色无效')
        result.append(tuple(point))
    return result


def export_mjcf(cells, resolution, origin, wall_height=2.5, wall_thickness=0.08, cloud_points=None):
    """Build an MJCF scene with extruded collision walls and RGB-D visual samples."""
    model = model_from_grid(cells, resolution, origin, wall_height, wall_thickness)
    cloud = _validated_cloud(cloud_points)
    bounds = model['bounds']
    center_x = (bounds['min_x'] + bounds['max_x']) / 2
    center_y = (bounds['min_y'] + bounds['max_y']) / 2
    extent = max(bounds['width'], bounds['height'], wall_height)
    lines = [
        '<mujoco model="lab_environment">',
        f'  <!-- map_origin="{model["origin"][0]:.6g} {model["origin"][1]:.6g}" '
        f'source_resolution="{model["source_resolution"]:.6g}" '
        f'model_resolution="{model["model_resolution"]:.6g}" '
        f'wall_height="{wall_height:.6g}" cloud_points="{len(cloud)}" -->',
        '  <compiler angle="radian" autolimits="true"/>',
        '  <option timestep="0.002" gravity="0 0 -9.81"/>',
        f'  <statistic center="{center_x:.6g} {center_y:.6g} {wall_height / 2:.6g}" extent="{extent:.6g}"/>',
        '  <worldbody>',
        '    <light name="key" type="directional" pos="0 0 8" dir="0 0 -1" diffuse="0.8 0.8 0.8"/>',
        f'    <geom name="floor" type="plane" pos="{center_x:.6g} {center_y:.6g} 0" '
        f'size="{max(bounds["width"] / 2 + 1, 2):.6g} {max(bounds["height"] / 2 + 1, 2):.6g} 0.1" '
        'rgba="0.76 0.78 0.74 1"/>',
    ]
    for index, segment in enumerate(model['segments'], start=1):
        lines.append(
            f'    <geom name="slam_wall_{index:05d}" type="box" '
            f'pos="{segment["x"]:.6g} {segment["y"]:.6g} {wall_height / 2:.6g}" '
            f'size="{segment["width"] / 2:.6g} {segment["depth"] / 2:.6g} {wall_height / 2:.6g}" '
            'rgba="0.58 0.65 0.58 1" contype="1" conaffinity="1"/>'
        )
    for index, point in enumerate(cloud, start=1):
        red, green, blue = (value / 255 for value in point[3:])
        lines.append(
            f'    <geom name="rgbd_point_{index:05d}" type="sphere" '
            f'pos="{point[0]:.6g} {point[1]:.6g} {point[2]:.6g}" size="0.018" '
            f'rgba="{red:.4g} {green:.4g} {blue:.4g} 0.9" '
            'contype="0" conaffinity="0" density="0"/>'
        )
    lines.extend(['  </worldbody>', '</mujoco>', ''])
    xml = '\n'.join(lines)
    # Parse our output before returning it so malformed XML never becomes a download.
    ET.fromstring(xml)
    return {
        'xml': xml,
        'cloud_count': len(cloud),
        **{key: value for key, value in model.items() if key != 'segments'},
    }
