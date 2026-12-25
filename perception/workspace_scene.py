"""Build a coarse scene from undistorted RGB detections and registered depth."""
import argparse
import json
from pathlib import Path
import numpy as np
from perception.spatial import surface, relations
from perception.semantic import WEIGHTS, detect
from perception.table_geometry import table_geometry
from PIL import Image, ImageDraw, ImageFont
from perception.depth_to_rgb import process as register_depth


def make_scene(folder, detections_path=None, reference=None):
    folder = folder.resolve()
    if not (folder / 'depth_on_rgb16.png').exists():
        register_depth(folder)
    meta = json.loads((folder / 'capture.json').read_text(encoding='utf-8'))
    rgb = Image.open(folder / 'rgb_undistorted.png').convert('RGB')
    raw = np.asarray(Image.open(folder / 'depth_on_rgb16.png'))
    h, w = raw.shape
    if rgb.size != (w, h): raise ValueError('RGB and registered depth dimensions differ')
    z = raw.astype(np.float64) * meta['depth_scale_mm']
    valid = (raw > 0) & (raw < 65535)
    k = np.asarray(meta['rgb']['intrinsics']).reshape(3, 3)
    if k[0, 0] <= 0 or k[1, 1] <= 0: raise ValueError('Invalid RGB camera intrinsics')
    detections = []
    if detections_path:
        source = json.loads(detections_path.read_text(encoding='utf-8'))
        if source.get('image') != 'rgb_undistorted.png' or source.get('image_size') != [w, h]:
            raise ValueError('Detection image must be rgb_undistorted.png with matching image_size')
        if source.get('capture_folder') != folder.name:
            raise ValueError('Detection capture_folder must match the current capture folder')
        detections = source['objects']
    coverage = []
    for iy in range(4):
        for ix in range(4):
            xa, xb = ix*w//4, (ix+1)*w//4
            ya, yb = iy*h//4, (iy+1)*h//4
            m = valid[ya:yb, xa:xb]
            coverage.append({'row': iy, 'column': ix, 'bbox_xyxy': [xa, ya, xb, yb],
                             'valid_depth_fraction': round(float(m.mean()), 4)})
    overlay = rgb.copy()
    draw = ImageDraw.Draw(overlay)
    font_path = Path('C:/Windows/Fonts/msyh.ttc')
    font = ImageFont.truetype(str(font_path), 16) if font_path.exists() else ImageFont.load_default()
    plane, candidates = table_geometry(folder, z, valid, k, draw)
    source_name = 'external detections' if detections_path else 'none'
    local_reference = WEIGHTS.parent / 'reference.json'
    if reference is None and local_reference.exists():
        reference = local_reference
    if not detections_path and WEIGHTS.exists():
        detections = detect(rgb, plane['roi_xy'], folder, reference)
        source_name = WEIGHTS.name + ('/visual' if reference else '/text')
    objects = []
    for i, detection in enumerate(detections, 1):
        box = detection['bbox_xyxy']
        if len(box) != 4 or any(type(v) is not int for v in box): raise ValueError('Bounding boxes must contain four integers')
        x0, y0, x1, y1 = box
        if not (0 <= x0 < x1 <= w and 0 <= y0 < y1 <= h): raise ValueError(f'Invalid bbox {box}')
        mask = detection.get('mask') if not detections_path else None
        selected = valid[y0:y1, x0:x1].copy()
        area = selected.size
        if mask is not None:
            selected &= mask[y0:y1, x0:x1]
            area = int(mask[y0:y1, x0:x1].sum())
        ys, xs = np.nonzero(selected)
        xs, ys = xs+x0, ys+y0
        values = z[ys, xs]
        fraction = len(values) / area if area else 0
        xyz = np.empty((0, 3))
        stats = None
        if len(values):
            xyz = np.stack(((xs-k[0,2])*values/k[0,0], (ys-k[1,2])*values/k[1,1], values), axis=1)
            stats = {'depth_p10_p50_p90_mm': np.percentile(values, [10, 50, 90]).round(2).tolist(),
                     'region_xyz_median_mm': np.median(xyz, axis=0).round(2).tolist(),
                     'meaning': 'statistics of valid region pixels, may include other objects and background'}
        objects.append({'id': detection.get('id', str(i)), 'label': detection['label'],
                        'semantic_source': detection.get('source', 'unspecified'), 'bbox_rgb_undistorted_xyxy': box,
                        'valid_depth_pixels': int(len(values)), 'valid_depth_fraction': round(fraction, 4),
                        'parent_confidence': detection.get('parent_score'),
                        'mask_file': detection.get('mask_file'), 'confidence': detection.get('score'),
                        'region_pixels': area, 'region_observation': stats, 'object_position_camera_mm': None,
                        'height_above_table_mm': None, 'position_status': 'mask_observation' if mask is not None else 'unverified_no_object_mask',
                        'surface': surface(xyz, fraction, plane) if mask is not None else {'status': 'no_mask'},
                        'supporting_surface': None})
        draw.rectangle(box, outline=(255, 80, 20), width=3)
        draw.text((x0, max(0, y0-20)), str(detection['label']), font=font, fill='yellow', stroke_width=1, stroke_fill='black')
    result = {'schema_version': 'workspace_scene_v1', 'capture_folder': folder.name,
              'timestamp_us': {'rgb': meta['rgb']['timestamp_us'], 'depth': meta['depth']['timestamp_us']},
              'image_frame': 'undistorted RGB', 'coordinate_frame': 'RGB camera optical frame, mm',
              'robot_transform': None, 'semantic_detection_source': source_name,
              'depth_valid_fraction': round(float(valid.mean()), 4), 'coverage_grid_4x4': coverage,
              'table_plane': plane, 'geometry_candidates': candidates,
              'objects': objects, 'relations': relations(objects),
              'spatial_convention': 'RGB optical +X right +Y down +Z away. Deltas are to minus from. Surface samples are not object centers. Heights over fitted table are not thickness. Long axis from projected +X toward image down modulo 180.',
              'limitations': ['Pixel coverage does not measure depth accuracy or independent sample count',
                              'Bounding-box depth may belong to other objects or background',
                              'RGB-depth registration and RGB-frame coordinates require physical validation']}
    (folder / 'workspace_scene.json').write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
    overlay.save(folder / 'workspace_scene_overlay.png')
    print(f"Scene saved: {folder / 'workspace_scene.json'}, objects={len(objects)}, depth coverage={valid.mean():.1%}")
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--detections', type=Path, help='Object detections in undistorted RGB coordinates')
    parser.add_argument('--reference', type=Path, help='Reference image and example boxes JSON')
    args = parser.parse_args()
    if args.reference and (args.detections or not WEIGHTS.exists()):
        parser.error('Visual prompts require YOLOE weights and no external detections')
    make_scene(args.folder, args.detections, args.reference)
