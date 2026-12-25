"""Replay PCB detections against per-frame annotations in undistorted RGB."""
import argparse
import json
from pathlib import Path

from PIL import Image, ImageDraw

from perception.semantic import detect


def evaluate(root, reference, annotations, output):
    output.mkdir(parents=True, exist_ok=True)
    totals = dict(tp=0, fp=0, fn=0)
    rows = []
    for frame, truth in annotations.items():
        folder = root / frame
        rgb = Image.open(folder / 'rgb_undistorted.png').convert('RGB')
        scene = json.loads((folder / 'workspace_scene.json').read_text(encoding='utf8'))
        target = output / frame
        target.mkdir(parents=True, exist_ok=True)
        results = detect(rgb, scene['table_plane']['roi_xy'], target, reference)
        boards = [d for d in results if any(s in d['label'].lower()
                  for s in ('pcb', 'circuit board', '\u7535\u8def\u677f'))]
        candidates = []
        draw = ImageDraw.Draw(rgb)
        for i, (x,y,r,b) in enumerate(truth):
            draw.rectangle((x,y,r,b), outline='cyan', width=2)
            for j, det in enumerate(boards):
                u,v,w,h = det['bbox_xyxy']
                overlap = max(0,min(r,w)-max(x,u))*max(0,min(b,h)-max(y,v))
                iou = overlap / ((r-x)*(b-y)+(w-u)*(h-v)-overlap)
                if iou >= 0.5:
                    candidates.append((iou,i,j))
        matched, used = set(), set()
        for _, i, j in sorted(candidates, reverse=True):
            if i not in matched and j not in used:
                matched.add(i)
                used.add(j)
        for j, det in enumerate(boards):
            draw.rectangle(det['bbox_xyxy'], outline='lime' if j in used else 'red', width=2)
        rgb.save(target / 'check.png')
        counts = dict(tp=len(used), fp=len(boards)-len(used), fn=len(truth)-len(matched))
        for key in counts:
            totals[key] += counts[key]
        rows.append(dict(frame=frame, truth=truth, predictions=[(d['bbox_xyxy'],d['source']) for d in boards], **counts))
        print(rows[-1], flush=True)
    report = dict(totals=totals, frames=rows)
    (output / 'report.json').write_text(json.dumps(report, indent=2), encoding='utf8')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('annotations', type=Path)
    parser.add_argument('--output', type=Path, default=Path('build/pcb-eval'))
    parser.add_argument('--reference', type=Path, default=Path('models/reference.json'))
    args = parser.parse_args()
    evaluate(Path('captures'), args.reference,
             json.loads(args.annotations.read_text(encoding='utf-8-sig')), args.output)
