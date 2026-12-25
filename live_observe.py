"""Capture RGB-D scenes repeatedly and produce observation-only grasp proposals."""
import argparse
import json
import queue
import subprocess
import sys
import time
import threading
from contextlib import nullcontext
from uuid import uuid4
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parent
from perception.workspace_scene import make_scene
from agent.deepseek_vision import detect as deepseek_detect
from agent.scene_brief import save_brief
from agent.agent_planner import review as agent_review
from agent.scene_memory import SceneMemory
from agent.plan_freshness import publish
from agent.live_review import LiveReview


class CaptureSession:
    def __init__(self, executable, serial, full_archive):
        command = [str(executable), serial, '--session']
        if not full_archive:
            command.append('--lightweight')
        self.process = subprocess.Popen(command, cwd=ROOT,
                                        stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
                                        encoding='ascii', errors='replace')
        self.responses = queue.Queue()
        self.reader = threading.Thread(target=self.read_responses, daemon=True)
        self.reader.start()

    def read_responses(self):
        with self.process.stdout as lines:
            for line in lines:
                if line.strip() == 'FRAME_READY':
                    self.responses.put(True)
                else:
                    print(line.rstrip(), flush=True)
        self.responses.put(False)

    def capture(self, folder):
        self.process.stdin.write(str(folder.relative_to(ROOT)) + '\n')
        self.process.stdin.flush()
        try:
            ready = self.responses.get(timeout=45)
        except queue.Empty as error:
            raise RuntimeError('Camera session did not return a frame in 45 seconds') from error
        if not ready:
            raise RuntimeError('Camera session exited before saving the frame')

    def close(self):
        try:
            self.process.stdin.close()
            self.process.wait(timeout=5)
        except (OSError, subprocess.TimeoutExpired):
            self.process.kill()
            self.process.wait()
        self.reader.join(timeout=1)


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
    parser.add_argument('--replay', type=Path, nargs='+', help='replay capture folders in chronological order')
    parser.add_argument('--backend', choices=['yolo', 'deepseek'], default='yolo')
    parser.add_argument('--reference', type=Path, help='YOLOE reference JSON for live detection or replay')
    parser.add_argument('--key-file', type=Path, default=ROOT.parent.parent / 'ds_key.txt')
    parser.add_argument('--model', default='deepseek-flash')
    parser.add_argument('--full-archive', action='store_true', help='export native point clouds and previews')
    parser.add_argument('--max-observation-age', type=float, default=5.0,
                        help='seconds from host frame receipt before the planning observation expires')
    parser.add_argument('--single-shot', action='store_true', help='reopen the camera for each capture')
    parser.add_argument('--agent-review', action='store_true', help='send structured scene data to DeepSeek for a text review')
    args = parser.parse_args()
    if args.reference and (args.backend != 'yolo' or not args.reference.is_file()):
        parser.error('--reference requires the YOLO backend and an existing reference JSON')
    if not (0 < args.interval < float('inf') and 0 < args.max_observation_age < float('inf')) or args.count < 0:
        parser.error('interval and maximum observation age must be finite and positive; count must be nonnegative')
    memory = SceneMemory()
    if args.replay:
        for capture in args.replay:
            folder = capture.resolve()
            if args.backend == 'deepseek':
                detections = deepseek_detect(folder, args.key_file, args.model)
                scene = make_scene(folder, detections_path=detections)
            elif args.reference:
                scene = make_scene(folder, reference=args.reference.resolve())
            else:
                scene = json.loads((folder / 'workspace_scene.json').read_text(encoding='utf-8'))
            scene['scene_memory'] = memory.update(scene)
            print(write_plan(folder, scene), flush=True)
            brief_path = save_brief(folder, scene)
            print(brief_path, flush=True)
            if args.agent_review:
                print(agent_review(folder, json.loads(brief_path.read_text(encoding='utf-8')), args.key_file, args.model), flush=True)
        return
    executable = ROOT / 'build' / 'Release' / 'fm811_capture.exe'
    if not executable.exists():
        raise SystemExit('Build the camera capture executable first using run-capture.ps1')
    session = None if args.single_shot else CaptureSession(executable, args.serial, args.full_archive)
    latest = ROOT / 'captures' / f'live-{uuid4().hex}' / 'latest_observation.json'
    latest.parent.mkdir(parents=True)
    reviewer = LiveReview(latest, args.key_file, args.model) if args.agent_review else None
    try:
        observe(args, executable, memory, session, latest, reviewer)
    finally:
        try:
            if session:
                session.close()
        finally:
            if reviewer:
                reviewer.close()


def observe(args, executable, memory, session, latest, reviewer):
    index = 0
    print(f'Latest observation state: {latest}', flush=True)
    while args.count == 0 or index < args.count:
        start = time.monotonic()
        folder = ROOT / 'captures' / datetime.now().strftime('%Y%m%d-%H%M%S-%f')
        try:
            timings = {'archive_mode': 'full' if args.full_archive else 'lightweight'}
            if session:
                session.capture(folder)
            else:
                command = [str(executable), args.serial, str(folder.relative_to(ROOT))]
                if not args.full_archive:
                    command.append('--lightweight')
                subprocess.run(command, cwd=ROOT, check=True, timeout=45)
            capture_completed_us = time.time_ns() // 1000
            timings['capture_ms'] = round((time.monotonic()-start)*1000)
            native_timing = folder / 'native_timing.json'
            if native_timing.exists():
                timings['camera'] = json.loads(native_timing.read_text(encoding='utf-8'))
            received_us = timings.get('camera', {}).get('host_received_unix_us')
            timings['host_receipt_basis'] = 'sdk_fetch' if received_us is not None else 'capture_complete'
            if received_us is None:
                received_us = capture_completed_us
            stage = time.monotonic()
            command = [sys.executable, '-m', 'perception.depth_to_rgb', str(folder)]
            if args.full_archive:
                subprocess.run([sys.executable, '-m', 'perception.convert_capture', str(folder)], cwd=ROOT, check=True, timeout=60)
            else:
                command.append('--no-previews')
            subprocess.run(command, cwd=ROOT, check=True, timeout=60)
            timings['prepare_rgbd_ms'] = round((time.monotonic()-stage)*1000)
            stage = time.monotonic()
            detections = deepseek_detect(folder, args.key_file, args.model) if args.backend == 'deepseek' else None
            scene = make_scene(folder, detections_path=detections, reference=args.reference)
            timings['recognition_and_geometry_ms'] = round((time.monotonic()-stage)*1000)
            scene['scene_memory'] = memory.update(scene)
            plan = write_plan(folder, scene)
            brief = save_brief(folder, scene)
            with reviewer.lock if reviewer else nullcontext():
                source = publish(latest, scene, received_us, time.time_ns() // 1000, args.max_observation_age)
                if reviewer:
                    reviewer.on_observation(source)
            (folder / 'observation_status.json').write_text(json.dumps(source, indent=2), encoding='utf-8')
            timings['host_receive_to_publish_ms'] = source['host_receive_to_publish_ms']
            if reviewer:
                timings['agent_review_submission'] = reviewer.submit(folder, brief, source)
            timings['total_ms'] = round((time.monotonic()-start)*1000)
            (folder / 'observation_timing.json').write_text(json.dumps(timings, indent=2), encoding='utf-8')
            print(f'Observation ready: {plan}', flush=True)
            print(f'Agent input ready: {brief}', flush=True)
        except (subprocess.SubprocessError, OSError, ValueError, RuntimeError) as exc:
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
