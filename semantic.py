"""Local YOLOE instance masks on the rectified RGB grid."""
from pathlib import Path
import json
from PIL import Image
import cv2
import numpy as np

WEIGHTS = Path(__file__).resolve().parent / 'models/yoloe-11s-seg.pt'
CLASSES = ['printed circuit board', 'cardboard box', 'book', 'bottle', 'tray', 'cup']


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
        names = [item['label'] for item in examples]
        options['refer_image'] = str(reference.parent / spec['image'])
        options['visual_prompts'] = {
            'bboxes': np.array([item['bbox_xyxy'] for item in examples], dtype=np.float32),
            'cls': np.arange(len(names), dtype=np.int32)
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
            x, y, w, h = cv2.boundingRect(mask.astype(np.uint8))
            label = names[int(box.cls.item())]
            score = round(box.conf.item(), 3)
            number = len(detections) + 1
            mode = 'visual' if reference else 'text'
            name = f'{mode}_instance_{number}.png'
            Image.fromarray(mask).save(folder / name)
            preview[mask] = preview[mask] * 0.5 + np.array([0, 110, 110])
            cv2.putText(preview, f'#{number} {score}', (x, max(16, y)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 40, 40), 2)
            detections.append(dict(label=label, source=WEIGHTS.name, score=score,
                                   bbox_xyxy=[x,y,x+w,y+h], mask=mask, mask_file=name))
    Image.fromarray(preview).save(folder / 'instances.png')
    return detections
