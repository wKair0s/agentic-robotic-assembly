"""Evaluate whether an observation still backs a planning result."""
import json
import math
import time
from pathlib import Path
from agent.scene_memory import overlap

ACCEPTED = ('current_observation', 'revalidated_observation')


def assess(source, latest, now_us):
    if latest['tracking_status'] != 'updated':
        return 'observation_unverified'
    if now_us >= min(source['expires_unix_us'], latest.get('expires_unix_us', source['expires_unix_us'])):
        return 'expired'
    if source['capture_folder'] != latest['capture_folder']:
        before, after = source.get('tracks'), latest.get('tracks')
        if not before or after is None:
            return 'scene_changed' if latest['changes'] else 'newer_observation'
        if before.keys() != after.keys():
            return 'scene_changed'
        for oid, old in before.items():
            new = after[oid]
            if old['association'] == 'ambiguous' or new['association'] != 'matched':
                return 'observation_unverified'
            a, b = old['box'], new['box']
            shift = math.hypot((b[0]+b[2]-a[0]-a[2])/2, (b[1]+b[3]-a[1]-a[3])/2)
            if shift >= 12 or overlap(a, b) < 0.65:
                return 'scene_changed'
            if (old['depth_mm'] is None or new['depth_mm'] is None or
                    old['depth_fraction'] < 0.5 or new['depth_fraction'] < 0.5):
                return 'observation_unverified'
            if abs(old['depth_mm'] - new['depth_mm']) >= 20:
                return 'scene_changed'
        return 'revalidated_observation'
    if any(item['association'] == 'ambiguous' for item in source.get('tracks', {}).values()):
        return 'observation_unverified'
    return 'current_observation'


def publish(path, scene, host_received_us, now_us, max_age_seconds):
    memory = scene['scene_memory']
    changes = [item for item in memory['observed'] if item['association'] != 'matched']
    changes.extend({'track_id': tid, 'association': 'unobserved'} for tid in memory['unobserved_ids'])
    objects = {obj['id']: obj for obj in scene['objects']}
    tracks = {}
    for item in memory['observed']:
        obj = objects[item['detection_id']]
        depth = (obj.get('region_observation') or {}).get('depth_p10_p50_p90_mm')
        tracks[item['track_id']] = {
            'association': item['association'],
            'box': obj['bbox_rgb_undistorted_xyxy'],
            'depth_fraction': obj.get('valid_depth_fraction', 0),
            'depth_mm': depth[1] if depth else None,
        }
    source = {
        'capture_folder': scene['capture_folder'],
        'camera_timestamp_us': scene.get('timestamp_us'),
        'host_received_unix_us': host_received_us,
        'published_unix_us': now_us,
        'host_receive_to_publish_ms': round((now_us - host_received_us) / 1000, 3),
        'expires_unix_us': host_received_us + round(max_age_seconds * 1_000_000),
        'tracking_status': memory['status'],
        'object_count': len(scene['objects']),
        'changes': changes,
        'tracks': tracks,
    }
    source['status_at_publication'] = assess(source, source, now_us)
    path = Path(path)
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(source, indent=2), encoding='utf-8')
    temporary.replace(path)
    return source


if __name__ == '__main__':
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path, help='observation_status.json from the plan source frame')
    parser.add_argument('latest', type=Path, help='latest_observation.json from the same session')
    args = parser.parse_args()
    print(assess(json.loads(args.source.read_text(encoding='utf-8')),
                 json.loads(args.latest.read_text(encoding='utf-8')), time.time_ns() // 1000))
