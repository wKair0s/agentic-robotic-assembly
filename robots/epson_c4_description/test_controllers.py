import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

if __package__:
    from .controllers import controller, decode
else:
    from controllers import controller, decode


def sample(seq, ack=0, phase=0):
    return f"M3V1,{seq},{ack},{phase},1,C4-A601S\n0,0,0,0,0,0\n0,415,570,0,-90,-90\n"


class Controls(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

    def connect(self, mode="virtual"):
        with patch.object(Path, "read_text", side_effect=[sample(1), sample(2)]):
            return controller(mode, self.root, lite=True)

    def test_boundary(self):
        with self.assertRaises(ValueError):
            controller("real", self.root)
        for wrong in ("0,C4-A601S", "1,C4-A901S"):
            with self.assertRaises(ValueError):
                decode(sample(1).replace("1,C4-A601S", wrong))
        self.assertIsNone(decode(sample(1)[:-3]))

    def test_mirror(self):
        r = self.connect("mirror")
        with self.assertRaises(RuntimeError):
            r.move_joints([0] * 6)
        self.assertFalse(r.request.exists())

    def test_wrong_endpoint(self):
        r = self.connect()
        r.move_joints([5, 0, 0, 0, 0, 0])
        (self.root / "state.csv").write_text(sample(3, 1, 2))
        r.step()
        self.assertEqual(r.status, "fault")
        self.assertFalse(r.request.exists())

    def test_ack(self):
        r = self.connect()
        r.move_joints([0] * 6)
        for seq, phase, status in [(3, 1, "moving"), (4, 2, "done")]:
            (self.root / "state.csv").write_text(sample(seq, 1, phase))
            r.step()
            self.assertEqual(r.status, status)
        self.assertFalse(r.request.exists())

    def test_stale(self):
        r = self.connect()
        r.seen -= 5
        with self.assertRaises(RuntimeError):
            r.move_joints([0] * 6)
        self.assertFalse(r.request.exists())
