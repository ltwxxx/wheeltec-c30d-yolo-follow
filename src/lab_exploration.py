"""Read-only frontier planning on a ROS occupancy grid, independent of any drive interface."""

import base64
from io import BytesIO
import math

import numpy as np
from PIL import Image
from scipy import ndimage
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra
from scipy.spatial import cKDTree

from room_grid import AUTO_CLEARANCE_M, BODY_RADIUS_M, RoomGrid, required_spacing, route_gap


# Prefer wide lanes, but allow a narrower route when it retains the full body margin.
PREFERRED_SPACING_M = .35
VIEW_M = 2.5
MAX_CELLS = 400_000
MAX_RAYS = 2_000_000


def decode_grid(data):
    w, h = data['width'], data['height']
    if type(w) is not int or type(h) is not int or min(w, h) < 2 or w * h > MAX_CELLS:
        raise ValueError('地图尺寸超出补图预览范围')
    with Image.open(BytesIO(base64.b64decode(data['image'], validate=True))) as image:
        if image.size != (w, h) or image.format != 'PNG' or image.mode != 'L':
            raise ValueError('地图编码与声明不一致')
        values = np.asarray(image)[::-1]
    if not np.isin(values, [0, 205, 254]).all() or not np.isfinite(data['origin']).all():
        raise ValueError('占据格或原点无效')
    return RoomGrid(np.where(values == 254, 0, np.where(values == 0, 100, -1)).astype(np.int8),
                    data['resolution'], data['origin'])


def scan_overlay(grid, scan):
    mapping = scan.get('mapping')
    age = scan.get('scan_age')
    if not mapping or not isinstance(age, (float, int)) or not 0 <= age <= .45:
        raise ValueError('等待新雷达和 SLAM 坐标')
    pose, origin, axes = [np.asarray(mapping[k], float) for k in ('pose', 'laser_xy', 'axes')]
    if (pose.shape != (3,) or origin.shape != (2,) or axes.shape != (2, 2)
            or not np.isfinite(pose).all() or not np.isfinite(origin).all()
            or not np.allclose(axes.T @ axes, np.eye(2), atol=.05)
            or np.linalg.norm(origin - pose[:2]) > .4):
        raise ValueError('雷达坐标变换无效')
    ranges = np.asarray(scan['ranges'], float)
    angles = scan['angle_min'] + np.arange(len(ranges)) * scan['angle_increment']
    valid = np.isfinite(ranges) & (ranges >= scan['range_min']) & (ranges < scan['range_max'])
    if (ranges.ndim != 1 or len(ranges) > 10000 or np.count_nonzero(valid) < 30
            or not np.isfinite(angles).all() or abs(scan['angle_increment']) * len(ranges) < 5):
        raise ValueError('有效雷达覆盖不足')
    points = np.array([np.cos(angles[valid]), np.sin(angles[valid])]) * ranges[valid]
    world = (axes @ points).T + origin
    cells = np.floor((world - grid.origin[:2]) / grid.res).astype(int)
    inside = ((cells >= 0) & (cells < grid.cells.shape[::-1])).all(axis=1)
    x, y = cells[inside].T
    hits = np.zeros_like(grid.cells, bool)
    hits[y, x] = True
    gap = ndimage.distance_transform_edt(grid.cells != 100)[y, x] * grid.res
    if len(gap) < 30 or inside.mean() < .7 or np.median(gap) > .30:
        raise ValueError('实时回波与地图偏差较大，请先复核定位')
    return pose.tolist(), hits, round(float(np.median(gap)), 3)


def _routes(allowed, clear, res, start):
    """Eight-connected weighted shortest paths. Both side cells must allow diagonal travel."""
    h, w = allowed.shape
    index = np.full((h, w), -1, dtype=np.int32)
    cells = np.argwhere(allowed)
    index[allowed] = np.arange(len(cells))
    cost = 1 + 2.5 * np.exp(-np.maximum(0, clear - PREFERRED_SPACING_M) / .14)
    sources, dests, weights = [], [], []
    for dy, dx in ((1, 0), (0, 1), (1, 1), (1, -1)):
        y, x = cells.T
        valid = (y + dy < h) & (x + dx >= 0) & (x + dx < w)
        y, x = y[valid], x[valid]
        valid = allowed[y + dy, x + dx] & allowed[y, x + dx] & allowed[y + dy, x]
        y, x = y[valid], x[valid]
        sources.append(index[y, x])
        dests.append(index[y + dy, x + dx])
        weights.append((cost[y, x] + cost[y + dy, x + dx]) * (.5 * res * math.hypot(dx, dy)))
    graph = csr_matrix((np.concatenate(weights), (np.concatenate(sources), np.concatenate(dests))),
                       shape=(len(cells), len(cells)))
    costs, parent = dijkstra(graph, directed=False, indices=index[start], return_predecessors=True)
    return cells, costs, parent


def _visible(free, starts, ends):
    # Trace each ray to the first unknown cell, rejecting diagonal cracks between obstacles.
    delta = ends - starts
    n = np.max(abs(delta), axis=1)
    visible = np.ones(len(n), bool)
    prev = starts
    for step in range(1, int(n.max(initial=0)) + 1):
        active = np.flatnonzero(visible & (step <= n))
        if not len(active):
            break
        points = starts[active] + np.rint(delta[active] * step / n[active, None]).astype(int)
        y0, x0 = prev[active].T
        y, x = points.T
        diagonal = (x0 != x) & (y0 != y)
        visible[active] &= ((step == n[active]) | free[y, x]) & (
            ~diagonal | (free[y0, x] & free[y, x0]))
        if step == 1:
            prev = starts.copy()
        prev[active] = points
    return visible


def bounds_mask(grid, bounds):
    if bounds is None:
        return np.ones_like(grid.cells, bool)
    if (not isinstance(bounds, list) or len(bounds) != 4 or
            not all(type(v) in (float, int) and math.isfinite(v) for v in bounds)):
        raise ValueError('框选区域格式无效')
    x0, y0, x1, y1 = bounds
    if x1 <= x0 or y1 <= y0:
        raise ValueError('请重新框选补扫范围')
    h, w = grid.cells.shape
    x = grid.origin[0] + (np.arange(w) + .5) * grid.res
    y = grid.origin[1] + (np.arange(h) + .5) * grid.res
    return ((y >= y0) & (y <= y1))[:, None] & ((x >= x0) & (x <= x1))


def clearance_field(grid, free, pose):
    padded = np.pad(np.asarray(free, dtype=bool), 1)
    spacing = ndimage.distance_transform_edt(padded)[1:-1, 1:-1] * grid.res
    # The first segment starts at the actual pose, not at the cell centre.
    # Measure it against blocked cells, including the padded map boundary.
    x, y = grid.cell(pose)
    origin = np.asarray(grid.world((x, y)))
    step = np.asarray(pose[:2]) - origin
    length_sq = step @ step
    if length_sq and spacing[y, x] > 0.:
        # Only centres within the nearest distance plus one half-diagonal
        # can be closer anywhere along this segment.
        radius = math.ceil(spacing[y, x] / grid.res) + 1
        x0, y0 = max(0, x + 1 - radius), max(0, y + 1 - radius)
        rows, cols = np.nonzero(~padded[y0:y + 2 + radius, x0:x + 2 + radius])
        delta = np.column_stack((cols + x0 - (x + 1), rows + y0 - (y + 1))) * grid.res
        fraction = np.clip((delta @ step) / length_sq, 0., 1.)
        spacing[y, x] = np.linalg.norm(delta - fraction[:, None] * step, axis=1).min()
    return spacing


def survey_wall_margin(res):
    # Keep the surface of an 8 cm simulated wall outside the same body envelope.
    return max(0., (.08 - res) / 2)


def plan(grid, pose, hits=None, bounds=None, blocked=(), *, review=False, survey=False):
    """Return paths to viewpoints. Never treat unknown cells, even inside the ROI, as drivable."""
    if grid.cells.size > MAX_CELLS or len(pose) != 3 or not np.isfinite(pose).all():
        raise ValueError('地图或车身位姿异常')
    start = grid.cell(pose[:2])[::-1]
    if not all(0 <= i < n for i, n in zip(start, grid.cells.shape)):
        raise ValueError('车身位置超出地图')
    res = grid.res
    free = grid.cells == 0
    if hits is not None:
        free &= ~hits
    if not isinstance(blocked, (tuple, list)) or len(blocked) > 12:
        raise ValueError('禁入框数量超限')
    for box in blocked:
        free &= ~bounds_mask(grid, box)
    clear = clearance_field(grid, free, pose)
    extra = survey_wall_margin(res) if survey else 0.
    radius = required_spacing(res) + extra
    allowed = clear > radius
    border = (grid.cells < 0) & ndimage.binary_dilation(free) & bounds_mask(grid, bounds)
    labels, _ = ndimage.label(border, structure=np.ones((3, 3)))
    sizes = np.bincount(labels.ravel())
    groups = np.flatnonzero(sizes >= max(3, round(.25 / res)))
    groups = groups[groups != 0]
    edge = np.argwhere(np.isin(labels, groups))
    result = dict(pose=list(pose), groups=len(groups), reachable_groups=0, padding_m=radius,
                  body_radius_m=BODY_RADIUS_M, auto_clearance_m=AUTO_CLEARANCE_M,
                  start_clearance=round(float(clear[start]), 3),
                  start_gap_m=math.floor((route_gap(clear[start], res) - extra) * 1000) / 1000,
                  review=review, simulation=False,
                  edges=edge[:, ::-1].tolist(), candidates=[], reason='')
    if not len(edge):
        result['reason'] = '所选范围没有连续的待补边界'
        return result
    if not allowed[start]:
        result['reason'] = '起点周围净空不足或落入禁入框，保留原地观察'
        return result
    if review:
        # A blocked frontier is not a promise of new space. Survey the visible face of the
        # obstruction separately and never score it as newly explored area.
        near = ndimage.distance_transform_edt(~np.isin(labels, groups)) * res
        surface = (grid.cells == 100) & ndimage.binary_dilation(free) & (near <= .55)
        edge = np.argwhere(surface)
        if not len(edge):
            result['reason'] = '附近没有可供复核的障碍轮廓'
            return result
    cells, cost, parent = _routes(allowed, clear, res, start)
    # Sample every ~15 cm, also keeping the local clearance peaks in narrow spaces.
    stride = max(1, round(.15 / res))
    peaks = (clear == ndimage.maximum_filter(clear, size=2 * stride + 1))
    ids = np.flatnonzero(np.isfinite(cost) & (((cells % stride == 0).all(axis=1))
                         | peaks[tuple(cells.T)] | (cost == 0)))
    tree = cKDTree(edge)
    counts = tree.query_ball_point(cells[ids], VIEW_M / res, return_length=True)
    if counts.sum() > MAX_RAYS or len(edge) > 12000:
        raise ValueError('范围过大，请框选一小块待补区域')
    nearby = tree.query_ball_point(cells[ids], VIEW_M / res)
    start_ids = np.repeat(ids, counts)
    end_ids = np.concatenate(nearby).astype(int)
    seen = np.zeros(len(end_ids), bool)
    for off in range(0, len(seen), 25000):
        s = slice(off, off + 25000)
        seen[s] = _visible(free, cells[start_ids[s]], edge[end_ids[s]])
    if not seen.any():
        result['reason'] = '边界被遮挡，已知空地内未找到可达观察位'
        return result
    views, starts, gains = np.unique(start_ids[seen], return_index=True, return_counts=True)
    visible_ends = end_ids[seen]
    if not review:
        result['reachable_groups'] = len(np.unique(labels[tuple(edge[visible_ends].T)]))
    # Discount costly paths and narrow viewpoints. Diversify across distinct visible boundaries.
    score = gains * np.minimum(clear[tuple(cells[views].T)] / .6, 1) / (1 + cost[views] * .32)
    covered = set()
    for order in np.argsort(-score, kind='stable'):
        idx = views[order]
        goal = cells[idx]
        section = visible_ends[starts[order]:starts[order] + gains[order]]
        if len(covered.intersection(section)) > .65 * len(section):
            continue
        if any(math.dist(goal[::-1], other['cell']) * res < .55 for other in result['candidates']):
            continue
        covered.update(section)
        view = edge[section]
        aim = view[np.argmin(np.linalg.norm(view - view.mean(axis=0), axis=1))]
        path = []
        while idx >= 0:
            path.append(cells[idx])
            idx = parent[idx]
        route = np.asarray(path[::-1])
        spacing = clear[tuple(route.T)]
        delta = aim - goal
        result['candidates'].append(dict(
            id='ABC'[len(result['candidates'])], cell=goal[::-1].tolist(), aim=aim[::-1].tolist(),
            xy=[round(v, 3) for v in grid.world(goal[::-1])], yaw=round(math.atan2(*delta), 4),
            path=route[:, ::-1].tolist(), visible=len(section),
            tight=np.flatnonzero(spacing < PREFERRED_SPACING_M).tolist(),
            distance=round(float(np.linalg.norm(np.diff(route, axis=0), axis=1).sum() * res), 2),
            min_clearance=round(float(spacing.min()), 3),
            min_gap_m=math.floor((route_gap(spacing.min(), res) - extra) * 1000) / 1000,
        ))
        if len(result['candidates']) == 3:
            break
    result['simulation'] = any(c['tight'] for c in result['candidates'])
    return result


def propose(grid, pose, hits=None, bounds=None, blocked=(), *, survey=False):
    """Review occluding surfaces without ever shrinking the clearance requirement."""
    original = plan(grid, pose, hits, bounds, blocked, survey=survey)
    if original['candidates'] or not original['groups']:
        return original
    alternative = plan(grid, pose, hits, bounds, blocked, review=True, survey=survey)
    if alternative['candidates']:
        alternative['reason'] = original['reason']
        return alternative
    return original
