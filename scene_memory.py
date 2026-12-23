"""Conservative association of observations from a fixed camera."""
import math


def overlap(a, b):
    width = max(0, min(a[2], b[2]) - max(a[0], b[0]))
    height = max(0, min(a[3], b[3]) - max(a[1], b[1]))
    intersection = width * height
    union = (a[2]-a[0])*(a[3]-a[1]) + (b[2]-b[0])*(b[3]-b[1]) - intersection
    return intersection / union if union else 0.0


class SceneMemory:
    def __init__(self, max_gap_seconds=30):
        self.max_gap_us = max_gap_seconds * 1_000_000
        self.tracks = {}
        self.next_id = 1
        self.timestamp = None

    def update(self, scene):
        timestamp = (scene.get('timestamp_us') or {}).get('rgb')
        if type(timestamp) is not int or timestamp <= 0:
            return {'status': 'timestamp_unknown', 'observed': [], 'unobserved_ids': []}
        if self.timestamp is not None and timestamp <= self.timestamp:
            return {'status': 'non_increasing_timestamp', 'observed': [], 'unobserved_ids': []}
        self.timestamp = timestamp
        expired = [tid for tid, track in self.tracks.items() if timestamp-track['timestamp_us'] > self.max_gap_us]
        for tid in expired:
            del self.tracks[tid]

        detections = scene['objects']
        options = []
        claim_counts = {}
        for obj in detections:
            box = obj['bbox_rgb_undistorted_xyxy']
            matches = [tid for tid, track in self.tracks.items()
                       if obj['label'] == track['label'] and overlap(box, track['box']) >= 0.3]
            options.append(matches)
            for tid in matches:
                claim_counts[tid] = claim_counts.get(tid, 0) + 1

        observed = []
        current_ids = set()
        for obj, matches in zip(detections, options):
            box = obj['bbox_rgb_undistorted_xyxy']
            tid = matches[0] if len(matches) == 1 and claim_counts[matches[0]] == 1 else None
            previous = self.tracks.get(tid)
            if previous is None:
                tid = f'object-{self.next_id:04d}'
                self.next_id += 1
            state = 'ambiguous' if matches and previous is None else 'new'
            if previous:
                old_box = previous['box']
                pixels = math.hypot((box[0]+box[2]-old_box[0]-old_box[2])/2,
                                    (box[1]+box[3]-old_box[1]-old_box[3])/2)
                state = 'reappeared' if previous['missed'] else 'image_shift' if pixels >= 12 else 'matched'
            if state != 'ambiguous':
                self.tracks[tid] = {'label': obj['label'], 'box': box, 'timestamp_us': timestamp, 'missed': False}
            current_ids.add(tid)
            observed.append({'detection_id': obj['id'], 'track_id': tid, 'association': state})

        unobserved = sorted(self.tracks.keys() - current_ids)
        for tid in unobserved:
            self.tracks[tid]['missed'] = True
        return {'status': 'updated', 'observed': observed, 'unobserved_ids': unobserved, 'expired_ids': expired}
