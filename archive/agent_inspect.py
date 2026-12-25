"""Summarize manually identified regions on the SDK-registered depth grid."""
import json
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw

folder = Path(__file__).resolve().parents[1] / 'captures' / '20261222-105724-873'
metadata = json.loads((folder / 'capture.json').read_text(encoding='utf-8'))
info = metadata['depth']
width, height = info['width'], info['height']
depth = np.fromfile(folder / 'depth16.raw', dtype='<u2').reshape(height, width) * metadata['depth_scale_mm']
intr = np.asarray(info['intrinsics']).reshape(3, 3)
image = Image.open(folder / 'rgb_on_depth.ppm').convert('RGB')
draw = ImageDraw.Draw(image)
regions = [('pcb', (269, 270, 310, 302)), ('black_box', (340, 167, 416, 258)),
           ('cup_region', (316, 51, 350, 88)), ('carton_region', (144, 185, 320, 322))]
objects = []
for name, (x0, y0, x1, y1) in regions:
    roi = depth[y0:y1, x0:x1]
    yy, xx = np.nonzero(roi > 0)
    zz = roi[yy, xx]
    xx, yy = xx + x0, yy + y0
    xyz = np.stack(((xx - intr[0, 2]) * zz / intr[0, 0],
                    (yy - intr[1, 2]) * zz / intr[1, 1], zz), axis=1) if len(zz) else None
    objects.append({'label': name, 'selection': 'Codex manual visual estimate on registered depth-grid image',
        'bbox_depth_xyxy': [x0, y0, x1, y1], 'valid_pixels': int(len(zz)),
        'valid_fraction': round(len(zz) / roi.size, 4),
        'depth_mm_p10_p50_p90': np.percentile(zz, [10, 50, 90]).round(1).tolist() if len(zz) else None,
        'median_region_xyz_mm': np.median(xyz, axis=0).round(1).tolist() if len(zz) else None,
        'height_above_table_mm': None,
        'warning': 'ROI includes any background, invalid areas and occluders. Values are region statistics, not verified object pose.'})
    draw.rectangle((x0, y0, x1, y1), outline='red', width=2)
    draw.text((x0, max(y0-13, 0)), name, fill='yellow', stroke_width=1, stroke_fill='black')
image.save(folder / 'agent_regions.png')
report = {'coordinate_frame': 'depth camera optical frame, mm', 'method': 'manual semantic regions and SDK registered image',
          'plane_status': 'unverified, heights omitted', 'objects': objects}
(folder / 'agent_scene.json').write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
print(json.dumps(report, ensure_ascii=False, indent=2))
