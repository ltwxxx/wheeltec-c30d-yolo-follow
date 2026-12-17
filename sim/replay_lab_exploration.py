"""Replay preview JSON against its exact SLAM snapshot without any vehicle connection."""

import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
from lab_exploration import decode_grid
from lab_mjcf import export_mjcf


def replay(result, radius=.20):
    """Check an idealized circular footprint, including interpolated samples and the return leg."""
    import mujoco

    if result.get('preview_only') is not True or not .10 <= radius <= .50:
        raise ValueError('需要演练快照和有效的车体半径')
    grid = decode_grid(result['snapshot'])
    scene = export_mjcf(grid.cells, grid.res, grid.origin)
    probe = ('<body name="footprint" pos="0 0 .16"><freejoint/>'
             f'<geom type="cylinder" size="{radius} .10" mass="1"/></body>')
    model = mujoco.MjModel.from_xml_string(scene['xml'].replace('</worldbody>', probe + '</worldbody>'))
    data = mujoco.MjData(model)
    reports = []
    for option in result['candidates']:
        route = option['path']
        if not route or tuple(route[0]) != grid.cell(result['pose']) or route[-1] != option['cell']:
            raise ValueError('路线端点不匹配')
        points = [np.asarray(result['pose'][:2])]
        for i, cell in enumerate(route):
            if not grid.safe(cell) or (i and math.dist(cell, route[i - 1]) > 1.42):
                raise ValueError('包含不连续或离开已知区域的路径')
            previous = points[-1]
            xy = np.asarray(grid.world(cell))
            steps = max(1, math.ceil(math.dist(xy, previous) / .01))
            points.extend(np.linspace(previous, xy, steps + 1)[1:])
        contacts = 0
        samples = points + points[-2::-1]
        for xy in samples:
            data.qpos[:2] = xy
            mujoco.mj_forward(model, data)
            contacts += int(data.ncon > 0)
        reports.append({'id': option['id'], 'outbound_m': option['distance'],
                        'samples': len(samples), 'contact_samples': contacts})
    return {'engine': mujoco.__version__, 'obstacle_boxes': scene['wall_count'],
            'radius_m': radius, 'routes': reports}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('snapshot', type=Path, help='Local response from the loopback preview service')
    args = parser.parse_args()
    report = replay(json.loads(args.snapshot.read_bytes()))
    print(json.dumps(report, indent=2))
    if not report['routes'] or any(row['contact_samples'] for row in report['routes']):
        raise SystemExit(1)
