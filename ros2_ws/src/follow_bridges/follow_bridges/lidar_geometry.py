"""Laser geometry in camera optical coordinates (x right, y down, z forward)."""
import numpy as np
from .follow_settings import SETTINGS, TRIAL_BODY_CLEARANCE_M


def sector_clearances(scan, transform):
    """Minimum distance outside the chassis turning circle in base_link, metres."""
    ranges = np.asarray(scan.ranges, dtype=float)
    angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
    valid = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
    directions = np.column_stack((np.cos(angles[valid]), np.sin(angles[valid]), np.zeros(valid.sum())))
    q, t = transform.rotation, transform.translation
    axis = np.array([q.x, q.y, q.z])
    directions += 2 * np.cross(axis, np.cross(axis, directions) + q.w * directions)
    ends = directions[:, :2] * ranges[valid, None] + [t.x, t.y]
    # 0.20 m encloses the factory mini_mec footprint about base_link (13.15 x 11.6 cm half extents).
    body_radius = .20
    clearance = np.hypot(ends[:, 0], ends[:, 1]) - body_radius

    def bins(xy):
        return ((np.degrees(np.arctan2(xy[:, 1], xy[:, 0])) + 45) % 360 // 5).astype(int)

    ray_bins, hit_bins = bins(directions), bins(ends)
    result = {}
    for i, name in enumerate(('front', 'left', 'rear', 'right')):
        selected = clearance[hit_bins // 18 == i]
        covered = len(np.unique(ray_bins[ray_bins // 18 == i]))
        result[name] = {'clearance_m': round(float(selected.min()), 3) if len(selected) else None,
                        'covered_bins': covered, 'total_bins': 18}
    # Travel until the moving chassis circle plus its clearance first touches a return.
    radius = body_radius + TRIAL_BODY_CLEARANCE_M
    ahead = ends[(ends[:, 0] > 0) & (np.abs(ends[:, 1]) <= radius)]
    travel = None
    if len(ahead):
        travel = (ahead[:, 0] - np.sqrt(np.maximum(0., radius**2 - ahead[:, 1]**2))).min()
        travel = float(np.floor(max(0., travel) * 1000) / 1000)
    result['front']['trial_forward_travel_m'] = travel
    return result


def summarize_points(points, beam_indices, fx, fy, cx, cy):
    """Keep adjacent beams together; split spatial discontinuities, including leg gaps."""
    if not len(points):
        return [], None, None, []
    points = np.asarray(points, dtype=float)
    offset = SETTINGS.camera_to_front_m or 0.0
    corridor = (points[:, 2] > 0) & (np.abs(points[:, 0]) <= SETTINGS.body_half_width_m + SETTINGS.corridor_margin_m)
    nearest = float(points[corridor, 2].min() - offset) if corridor.any() else None
    splits = np.flatnonzero((np.diff(beam_indices) > 1) |
                           (np.linalg.norm(np.diff(points, axis=0), axis=1) > .16)) + 1
    clusters = []
    confirmed_front = []
    for group in np.split(points, splits):
        front = group[(group[:, 2] > 0) & (np.abs(group[:, 0]) <= SETTINGS.body_half_width_m + SETTINGS.corridor_margin_m)]
        if len(front) >= 2:
            confirmed_front.append(float(front[:, 2].min() - offset))
        visible = group[group[:, 2] > .03]
        if len(visible) < 3:
            continue
        x, y, z = visible.T
        u, v = fx * x / z + cx, fy * y / z + cy
        if not np.any((u >= 0) & (u <= 1) & (v >= 0) & (v <= 1)):
            continue
        clusters.append({"u": float(np.median(u)), "v": float(np.median(v)),
                         "u_min": float(u.min()), "u_max": float(u.max()),
                         "distance_m": float(np.percentile(z, 25)),
                         "width_m": float(np.ptp(x)), "count": len(visible),
                         "spread_m": float(np.ptp(z))})
    front = min(confirmed_front, default=None)
    visible = points[points[:, 2] > .03]
    x, y, z = visible.T
    u, v = fx * x / z + cx, fy * y / z + cy
    keep = (u >= 0) & (u <= 1) & (v >= 0) & (v <= 1)
    projected = np.round(np.column_stack((u[keep], v[keep], z[keep])), 4).tolist()
    return projected, front, nearest, clusters
