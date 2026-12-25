"""Fixed overhead station, rectified RGB pixel grid."""
import cv2
import numpy as np
from PIL import Image
from perception.analyze_scene import fit_table_plane


def table_geometry(folder, z, valid, k, overlay):
    h, w = z.shape
    # Conservative work area measured on frame 20261222-134221-567.
    polygon = np.rint(np.array([[90, 25], [742, 25], [796, 925], [142, 925]])
                      * [w / 1280, h / 960]).astype(np.int32)
    roi = cv2.fillPoly(np.zeros(z.shape, np.uint8), [polygon], 1).astype(bool)
    rows, cols = np.indices(z.shape)
    xyz = np.stack(((cols-k[0, 2])*z/k[0, 0], (rows-k[1, 2])*z/k[1, 1], z), axis=-1)
    samples = roi & valid & (z > 1690) & (z < 1990)
    plane = dict(status='unknown', roi_xy=polygon.tolist(),
                 valid_fraction=round(float(valid[roi].mean()), 4))
    heights = np.full(z.shape, np.nan, np.float32)
    if samples.sum() >= roi.sum() * 0.2:
        try:
            n, offset, mask = fit_table_plane(xyz, samples, 150, 12, 2026)
        except ValueError:
            plane['reason'] = 'unstable_fit'
        else:
            if n[2] < -0.95 and mask.sum() >= roi.sum() * 0.2:
                distances = xyz @ n + offset
                keep = roi & valid & (distances >= -20)
                heights[keep] = distances[keep]
                plane.update(status='estimated', normal=n.tolist(), offset_mm=float(offset),
                             inliers=int(mask.sum()),
                             median_abs_residual_mm=round(float(np.median(abs(distances[mask]))), 2))
            else:
                plane['reason'] = 'weak_or_tilted_plane'
    else:
        plane['reason'] = 'insufficient_table_depth'
    np.save(folder / 'height_mm.npy', heights)
    pixels = np.clip(np.nan_to_num(heights)*255/450, 0, 255).astype('uint8')
    preview = cv2.applyColorMap(pixels, cv2.COLORMAP_TURBO)
    preview[~np.isfinite(heights)] = 0
    Image.fromarray(preview[:, :, ::-1]).save(folder / 'height_map.png')
    return plane, segment(heights, xyz, overlay)


def segment(heights, xyz, overlay):
    foreground = (heights >= 20).astype('uint8')
    kernel = np.ones((5, 5), np.uint8)
    cleaned = cv2.morphologyEx(foreground, cv2.MORPH_OPEN, kernel)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(cleaned)
    objects = []
    for i in range(1, count):
        x, y, w, h, area = map(int, stats[i])
        if area < 300:
            continue
        region = labels == i
        points = xyz[region]
        contours, _ = cv2.findContours(region.astype('uint8'), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        index = len(objects)+1
        for contour in contours:
            poly = cv2.approxPolyDP(contour, 2, True).reshape(-1, 2).tolist()
            overlay.line([tuple(p) for p in poly + poly[:1]], fill='red', width=3)
        overlay.text((x, y), f'G{index}', fill='yellow', stroke_width=2, stroke_fill='black')
        objects.append(dict(id=f'G{index}', label='unknown', bbox_xyxy=[x,y,x+w,y+h],
                            valid_pixels=area, visible_median_xyz_mm=np.median(points, axis=0).round(1).tolist(),
                            height_p10_p50_p90_mm=np.percentile(heights[region], [10,50,90]).round(1).tolist()))
    return objects
