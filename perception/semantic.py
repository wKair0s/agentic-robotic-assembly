"""Local YOLOE instance masks on the rectified RGB grid."""
from pathlib import Path
import json
from PIL import Image
import cv2
import numpy as np

WEIGHTS = Path(__file__).resolve().parents[1] / 'models/yoloe-11s-seg.pt'
CLASSES = ['printed circuit board', 'cardboard box', 'book', 'bottle', 'tray', 'cup']


def separate_boards(image, mask, label):
    """Split paired green PCBs only when two similar rectangular regions are visible."""
    if not any(key in label.lower() for key in ('pcb', 'circuit board', '\u7535\u8def\u677f')):
        return [mask]
    x, y, w, h = cv2.boundingRect(mask.astype(np.uint8))
    rgb = image[y:y+h, x:x+w]
    green = (rgb[..., 0] < 0.85 * rgb[..., 1]) & mask[y:y+h, x:x+w]
    _, labels, stats, _ = cv2.connectedComponentsWithStats(green.astype(np.uint8))
    ids = np.flatnonzero(stats[1:, cv2.CC_STAT_AREA] >= max(100, mask.sum()*0.18)) + 1
    if len(ids) != 2:
        return [mask]
    areas = stats[ids, cv2.CC_STAT_AREA]
    if areas.min() < 0.65 * areas.max():
        return [mask]
    parts = []
    for idx in ids:
        points = cv2.findNonZero((labels == idx).astype(np.uint8))
        hull = cv2.convexHull(points)
        a, b = cv2.minAreaRect(points)[1]
        if min(a,b) < 0.55 * max(a,b) or cv2.contourArea(hull) < 0.75 * a * b:
            return [mask]
        part = np.zeros(mask.shape, np.uint8)
        cv2.fillConvexPoly(part, hull + np.array([x,y], np.int32), 1)
        parts.append(part.astype(bool) & mask)
    if (parts[0] & parts[1]).any() or (parts[0] | parts[1]).sum() < mask.sum()*0.65:
        return [mask]
    return parts


def green_pairs(image, roi):
    """Propose similar adjacent green squares at the current board scale."""
    green = (image[..., 0] < 0.8 * image[..., 1]) & (roi > 0)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(green.astype(np.uint8))
    candidates = []
    scale = image.shape[1] / 1280
    for idx in range(1, count):
        x, y, w, h, area = stats[idx]
        if not 600 * scale**2 <= area <= 2100 * scale**2:
            continue
        pts = cv2.findNonZero((labels == idx).astype(np.uint8))
        center, (a,b), angle = cv2.minAreaRect(pts)
        if min(a,b) < 30*scale or max(a,b) > 50*scale or area < 0.48*a*b:
            continue
        candidates.append((np.array(center), angle, cv2.convexHull(pts)))
    for i, (center, angle, hull) in enumerate(candidates):
        for j, (other, direction, _) in enumerate(candidates):
            distance = np.linalg.norm(center-other) / scale
            if i != j and 36 <= distance <= 65 and abs((angle-direction+45)%90-45) < 15:
                mask = np.zeros_like(roi)
                cv2.fillConvexPoly(mask, hull, 1)
                yield mask.astype(bool)
                break


def detect(rgb, polygon, folder, reference=None):
    from ultralytics import YOLOE

    image = np.asarray(rgb)
    roi = np.zeros(image.shape[:2], np.uint8)
    cv2.fillPoly(roi, [np.asarray(polygon, np.int32)], 1)
    model = YOLOE(str(WEIGHTS))
    names = CLASSES
    options = {}
    if reference:
        spec = json.loads(reference.read_text(encoding='utf8'))
        examples = spec['objects']
        names = list(dict.fromkeys(item['label'] for item in examples))
        options['refer_image'] = str(reference.parent / spec['image'])
        options['visual_prompts'] = {
            'bboxes': np.array([item['bbox_xyxy'] for item in examples], dtype=np.float32),
            'cls': np.array([names.index(item['label']) for item in examples], dtype=np.int32)
        }
    else:
        model.set_classes(names)
    result = model.predict(rgb, imgsz=960, conf=0.15, retina_masks=True,
                           agnostic_nms=True, verbose=False, **options)[0]
    detections = []
    preview = image.copy()
    if result.masks is not None:
        for box, tensor in zip(result.boxes, result.masks.data):
            mask = tensor.cpu().numpy() > 0.5
            if not mask.any() or roi[mask].mean() < 0.5:
                continue
            label = names[int(box.cls.item())]
            score = round(box.conf.item(), 3)
            parts = separate_boards(image, mask, label)
            for mask in parts:
                x, y, w, h = cv2.boundingRect(mask.astype(np.uint8))
                number = len(detections) + 1
                mode = 'visual' if reference else 'text'
                name = f'{mode}_instance_{number}.png'
                Image.fromarray(mask).save(folder / name)
                preview[mask] = preview[mask] * 0.5 + np.array([0, 110, 110])
                cv2.putText(preview, f'#{number}', (x, max(16, y)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 40, 40), 2)
                detections.append(dict(label=label, source=WEIGHTS.name, score=score if len(parts)==1 else None,
                                       parent_score=score if len(parts)>1 else None,
                                       bbox_xyxy=[x,y,x+w,y+h], mask=mask, mask_file=name))
    if reference:
        for mask in green_pairs(image, roi):
            if any((mask & d['mask']).sum() > 0.4 * mask.sum()
                   for d in detections if d['label'].lower() in ('pcb', 'printed circuit board', '\u7591\u4f3c\u7535\u8def\u677f')):
                continue
            x, y, w, h = cv2.boundingRect(mask.astype(np.uint8))
            name = f'green_pair_{len(detections)+1}.png'
            Image.fromarray(mask).save(folder / name)
            preview[mask] = preview[mask] * 0.5 + np.array([120, 80, 0])
            detections.append(dict(label='PCB candidate', source='green_pair_geometry',
                                   score=None, bbox_xyxy=[x,y,x+w,y+h], mask=mask, mask_file=name))
    Image.fromarray(preview).save(folder / 'instances.png')
    return detections
