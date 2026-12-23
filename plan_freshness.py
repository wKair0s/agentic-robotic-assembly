"""Evaluate whether an observation still backs a planning result."""
import json
import time
from pathlib import Path


def assess(source, latest, now_us):
    if latest['tracking_status'] != 'updated':
        return 'observation_unverified'
    if source['capture_folder'] != latest['capture_folder']:
        return 'scene_changed' if latest['changes'] else 'newer_observation'
    if now_us >= source['expires_unix_us']:
        return 'expired'
    return 'current_observation'


def publish(path, scene, host_received_us, now_us, max_age_seconds):
    memory = scene['scene_memory']
    changes = [item for item in memory['observed'] if item['association'] != 'matched']
    changes.extend({'track_id': tid, 'association': 'unobserved'} for tid in memory['unobserved_ids'])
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
