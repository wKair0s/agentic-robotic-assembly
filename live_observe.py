"""Capture RGB-D scenes repeatedly and produce observation-only grasp proposals."""
import argparse
import json
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
from workspace_scene import make_scene


def write_plan(folder, scene):
    proposals = []
    for obj in scene['objects']:
        observed = obj.get('surface', {})
        proposals.append({
            'object_id': obj['id'], 'label': obj['label'],
            'bbox_rgb_xyxy': obj['bbox_rgb_undistorted_xyxy'],
            'visible_surface_xyz_camera_mm': observed.get('sample_xyz_mm'),
            'depth_valid_fraction': obj['valid_depth_fraction'],
            'surface_status': observed.get('status'),
            'status': 'needs_gripper_and_geometry_verification',
            'grasp_pose': None,
            'unknowns': ['object boundary and graspable surfaces', 'gripper type and dimensions',
                         'obstacles and occluded surfaces', 'robot calibration and reachability'],
        })
    result = {'capture_folder': folder.name, 'scene_timestamp_us': scene['timestamp_us'],
              'coordinate_frame': scene['coordinate_frame'], 'execution_enabled': False,
              'meaning': 'Visual candidates for inspection. Surface samples are not grasp poses.',
              'proposals': proposals}
    path = folder / 'grasp_candidates.json'
    path.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
    return path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--serial', default='207000139786')
    parser.add_argument('--interval', type=float, default=10, help='minimum seconds between capture starts')
    parser.add_argument('--count', type=int, default=0, help='number of frames, 0 runs until Ctrl+C')
    parser.add_argument('--replay', type=Path, help='analyze an existing capture without the camera')
    args = parser.parse_args()
    if args.interval <= 0 or args.count < 0:
        parser.error('interval must be positive and count nonnegative')
    if args.replay:
        folder = args.replay.resolve()
        scene = json.loads((folder / 'workspace_scene.json').read_text(encoding='utf-8'))
        print(write_plan(folder, scene), flush=True)
        return
    executable = ROOT / 'build' / 'Release' / 'fm811_capture.exe'
    if not executable.exists():
        raise SystemExit('Build the camera capture executable first using run-capture.ps1')
    index = 0
    while args.count == 0 or index < args.count:
        start = time.monotonic()
        folder = ROOT / 'captures' / datetime.now().strftime('%Y%m%d-%H%M%S-%f')
        try:
            subprocess.run([str(executable), args.serial, str(folder.relative_to(ROOT))], cwd=ROOT, check=True, timeout=45)
            subprocess.run([sys.executable, str(ROOT / 'convert_capture.py'), str(folder)], cwd=ROOT, check=True, timeout=60)
            subprocess.run([sys.executable, str(ROOT / 'depth_to_rgb.py'), str(folder)], cwd=ROOT, check=True, timeout=60)
            scene = make_scene(folder)
            plan = write_plan(folder, scene)
            print(f'Observation ready: {plan}', flush=True)
        except (subprocess.SubprocessError, OSError, ValueError) as exc:
            print(f'Observation failed: {exc}', file=sys.stderr, flush=True)
            raise SystemExit(1) from exc
        index += 1
        if args.count == 0 or index < args.count:
            time.sleep(max(0, args.interval - (time.monotonic() - start)))


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print('\nStopped.', flush=True)
