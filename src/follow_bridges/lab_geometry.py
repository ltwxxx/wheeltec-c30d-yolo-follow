"""Geometry helpers for RGB-D samples registered in the SLAM map frame."""

import numpy as np


def project_depth_cloud(depth_mm, rgb, fx, fy, cx, cy, rotation, translation, *, stride=7,
                        min_depth_m=0.25, max_depth_m=6.0):
    """Project aligned 16-bit millimeter depth pixels into map-frame XYZRGB points."""
    depth = np.asarray(depth_mm)
    color = np.asarray(rgb)
    rotation = np.asarray(rotation, dtype=float)
    translation = np.asarray(translation, dtype=float)
    intrinsics = np.asarray((fx, fy, cx, cy), dtype=float)
    if depth.ndim != 2 or not depth.size or color.shape != (*depth.shape, 3):
        raise ValueError('彩色与深度图尺寸不匹配')
    if rotation.shape != (3, 3) or translation.shape != (3,) or not np.all(np.isfinite(rotation)):
        raise ValueError('相机位姿无效')
    if not np.all(np.isfinite(translation)) or not np.all(np.isfinite(intrinsics)) or fx <= 0 or fy <= 0:
        raise ValueError('相机内参或位姿无效')
    if type(stride) is not int or stride < 1:
        raise ValueError('点云采样步长无效')

    sampled_depth = depth[::stride, ::stride].astype(float) / 1000.0
    v, u = np.indices(sampled_depth.shape)
    u = u * stride
    v = v * stride
    valid = np.isfinite(sampled_depth) & (sampled_depth >= min_depth_m) & (sampled_depth <= max_depth_m)
    if not valid.any():
        return np.empty((0, 6), dtype=float)

    z = sampled_depth[valid]
    x = (u[valid] - cx) * z / fx
    y = (v[valid] - cy) * z / fy
    camera_points = np.column_stack((x, y, z))
    map_points = camera_points @ rotation.T + translation
    colors = color[::stride, ::stride][valid].astype(float)
    return np.column_stack((map_points, colors))
