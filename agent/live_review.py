"""Run at most one text review without blocking the observation loop."""
import json
import time
from concurrent.futures import ThreadPoolExecutor
from threading import Lock

from agent.agent_planner import review
from agent.plan_freshness import ACCEPTED, assess


class LiveReview:
    def __init__(self, latest, key_file, model, *, request=review):
        self.latest = latest
        self.lock = Lock()
        self.executor = ThreadPoolExecutor(max_workers=1)
        self.pending = None
        self.key_file = key_file
        self.model = model
        self.request = request
        self.source = None
        self.invalidated = None

    def on_observation(self, latest):
        """Called under the publication lock to remember intervening changes."""
        if self.source is not None and self.invalidated is None:
            status = assess(self.source, latest, time.time_ns() // 1000)
            if status not in ACCEPTED:
                self.invalidated = status

    def submit(self, folder, brief_path, source):
        if source['status_at_publication'] != 'current_observation' or not source.get('object_count'):
            return 'skipped_unverified_or_empty'
        if self.pending is not None and not self.pending.done():
            return 'busy'
        if self.pending is not None:
            self.pending.result()
        with self.lock:
            self.source = source
            self.invalidated = None
        self.pending = self.executor.submit(self.run, folder, brief_path, source)
        return 'submitted'

    def run(self, folder, brief_path, source):
        start = time.monotonic()
        result = {'capture_folder': source['capture_folder'], 'execution_enabled': False}
        staged = folder / 'agent_review_pending.json'
        try:
            brief = json.loads(brief_path.read_text(encoding='utf-8'))
            self.request(folder, brief, self.key_file, self.model, output_name=staged.name)
            with self.lock:
                latest = json.loads(self.latest.read_text(encoding='utf-8'))
                result['status'] = self.invalidated or assess(source, latest, time.time_ns() // 1000)
                result['latest_capture_folder'] = latest['capture_folder']
                if result['status'] in ACCEPTED:
                    staged.replace(folder / 'agent_review.json')
        except Exception as error:
            result['status'] = 'request_failed'
            result['error_type'] = type(error).__name__
            if isinstance(error, RuntimeError) and str(error).startswith('DeepSeek HTTP '):
                result['error'] = str(error)
        finally:
            staged.unlink(missing_ok=True)
        result['elapsed_ms'] = round((time.monotonic() - start) * 1000)
        (folder / 'agent_review_status.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
        print(f"Agent review {source['capture_folder']}: {result['status']}", flush=True)

    def close(self):
        self.executor.shutdown(wait=True)
        if self.pending is not None:
            self.pending.result()
