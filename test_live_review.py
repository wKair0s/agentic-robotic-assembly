import json
import tempfile
import time
import unittest
from pathlib import Path
from threading import Event

from live_review import LiveReview


class LiveReviewTests(unittest.TestCase):
    def test_inflight_response_is_checked_against_latest_observation(self):
        for expected in ('scene_changed', 'expired', 'current_observation'):
            with self.subTest(expected=expected), tempfile.TemporaryDirectory() as directory:
                folder = Path(directory)
                latest = folder / 'latest_observation.json'
                brief = folder / 'agent_brief.json'
                brief.write_text('{}')
                now = time.time_ns() // 1000
                source = dict(capture_folder='original', status_at_publication='current_observation',
                              object_count=1, tracking_status='updated', changes=[],
                              expires_unix_us=now + 10_000_000)
                latest.write_text(json.dumps(source))
                started, release = Event(), Event()

                def request(target, brief_data, key_file, model, *, output_name):
                    started.set()
                    if not release.wait(5):
                        raise RuntimeError('test timed out')
                    (target / output_name).write_text('{}')

                reviewer = LiveReview(latest, None, 'test', request=request)
                try:
                    self.assertEqual(reviewer.submit(folder, brief, source), 'submitted')
                    self.assertTrue(started.wait(5))
                    self.assertEqual(reviewer.submit(folder, brief, source), 'busy')
                    if expected == 'scene_changed':
                        latest.write_text(json.dumps(dict(source, capture_folder='new', changes=['unobserved'])))
                    elif expected == 'expired':
                        source['expires_unix_us'] = now
                finally:
                    release.set()
                    reviewer.close()
                result = json.loads((folder / 'agent_review_status.json').read_text())
                self.assertEqual(result['status'], expected)
                self.assertEqual((folder / 'agent_review.json').exists(), expected == 'current_observation')
                self.assertFalse((folder / 'agent_review_pending.json').exists())
