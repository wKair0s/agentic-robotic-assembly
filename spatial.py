"""Coarse visible surfaces only. All lengths are in millimetres."""
from itertools import combinations
import cv2
import numpy as np


def surface(points, coverage, plane):
    if len(points) < 50 or coverage < .5:
        return {'status': 'insufficient_depth'}
    lo, hi = np.percentile(points[:, 2], [10, 90])
    result = {'depth_span_mm': round(float(hi-lo), 2)}
    if hi-lo > 40:
        return dict(result, status='large_depth_spread')
    core = points[(points[:, 2] >= lo) & (points[:, 2] <= hi)]
    if not len(core):
        return dict(result, status='insufficient_depth')
    center = np.median(core, axis=0)
    sample = core[np.argmin(np.linalg.norm(core-center, axis=1))]
    result.update(status='observed', sample_xyz_mm=sample.round(2).tolist())
    if plane.get('status') != 'estimated':
        return result
    n = np.array(plane['normal'], dtype=float)
    x = np.array([1., 0., 0.]) - n*n[0]
    x /= np.linalg.norm(x)
    y = np.cross(x, n)
    xy = core @ np.stack([x, y], axis=1)
    _, (a, b), angle = cv2.minAreaRect(xy.astype(np.float32))
    small, large = sorted([a, b])
    result.update(height_over_table_mm=round(float(sample@n + plane['offset_mm']), 2),
                  visible_extent_mm=[round(large, 2), round(small, 2)],
                  long_axis_deg=round((angle + (90 if b > a else 0)) % 180, 2)
                  if small > 0 and large/small >= 1.2 else None)
    return result


def relations(objects):
    pairs = []
    for a, b in combinations(objects, 2):
        def midpoint(obj):
            x, y, r, d = obj['bbox_rgb_undistorted_xyxy']
            return np.array([(x+r)/2, (y+d)/2])
        dx, dy = midpoint(b)-midpoint(a)
        pair = {'from': a['id'], 'to': b['id'],
                'image_box_center_direction': [
                    'right' if dx > 5 else 'left' if dx < -5 else 'aligned',
                    'below' if dy > 5 else 'above' if dy < -5 else 'aligned'],
                'surface_delta_xyz_mm': None, 'table_height_delta_mm': None}
        p, q = a['surface'], b['surface']
        if 'sample_xyz_mm' in p and 'sample_xyz_mm' in q:
            delta = np.array(q['sample_xyz_mm']) - p['sample_xyz_mm']
            pair['surface_delta_xyz_mm'] = delta.round(2).tolist()
            if 'height_over_table_mm' in p and 'height_over_table_mm' in q:
                pair['table_height_delta_mm'] = round(q['height_over_table_mm']-p['height_over_table_mm'], 2)
        pairs.append(pair)
    return pairs
