"""Shared camera and pose helpers for the MuJoCo follow lessons."""
import math

import numpy as np

W, H = 320, 240
FY = (H / 2) / math.tan(math.radians(65.0 / 2))
PERSON_Z, CAR_Z = 0.61, 0.09
MIN_PIXELS = 20


def find_person(img):
    """Return the orange target's bearing and pixel count, or None if absent."""
    red, green = img[..., 0].astype(int), img[..., 1].astype(int)
    xs = np.nonzero((red > 90) & (red - green > 35))[1]
    return (-math.atan((xs.mean() - W / 2) / FY) if xs.size >= MIN_PIXELS else None, xs.size)


def clamp_person(data, per_q, per_v):
    """Keep the dragged target upright, grounded, and stationary between frames."""
    data.qpos[per_q + 2] = PERSON_Z
    data.qpos[per_q + 3:per_q + 7] = (1.0, 0.0, 0.0, 0.0)
    data.qvel[per_v:per_v + 6] = 0.0


def clamp_car(data, car_q, car_v):
    """Keep the dragged car level and grounded while preserving its yaw."""
    w, x, y, z = data.qpos[car_q + 3:car_q + 7]
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    data.qpos[car_q + 2] = CAR_Z
    data.qpos[car_q + 3] = math.cos(yaw / 2)
    data.qpos[car_q + 4:car_q + 6] = (0.0, 0.0)
    data.qpos[car_q + 6] = math.sin(yaw / 2)
    data.qvel[car_v + 2] = 0.0
    data.qvel[car_v + 3:car_v + 5] = 0.0
