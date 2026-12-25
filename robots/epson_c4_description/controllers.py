"""C4 control backends. Only a manually started RC+ dry-run peer is supported."""

import time
from pathlib import Path
from tempfile import NamedTemporaryFile

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

if __package__:
    from .c4_sim import C4Sim, six, transform
else:
    from c4_sim import C4Sim, six, transform


def controller(backend="sim", exchange=None, lite=None):
    if backend == "sim":
        return C4Sim(lite)
    if backend not in ("mirror", "virtual") or not exchange:
        raise ValueError(
            "Use sim, or mirror/virtual with an exchange directory. Hardware disabled."
        )
    return VirtualC4(exchange, backend, lite)


def decode(raw):
    rows = raw.splitlines()
    if len(rows) != 3 or not raw.endswith("\n"):
        return None  # publication in progress
    version, seq, ack, phase, dry, model = map(str.strip, rows[0].split(","))
    if (version, dry, model) != ("M3V1", "1", "C4-A601S"):
        raise ValueError("Wrong protocol, dry-run flag or robot")
    seq, ack, phase = int(seq), int(ack), int(phase)
    if seq < 1 or ack < 0 or phase not in (-1, 0, 1, 2, 3):
        raise ValueError("Invalid peer state")
    return seq, ack, phase, six(rows[1].split(",")), six(rows[2].split(","))


class VirtualC4(C4Sim):
    """Shared model for checks and display. RC+ owns motion and joint feedback."""

    def __init__(self, exchange, backend="mirror", lite=None):
        super().__init__(lite)
        self.backend = backend
        self.folder = Path(exchange)
        self.request = self.folder / "request.csv"
        self.payload = None
        self.seq = self.ack = self.phase = 0
        self.src_pose = None
        self.began = self.seen = time.monotonic()
        while time.monotonic() - self.began < 3:
            prev = self.seq
            if self._poll() and prev:
                return
            time.sleep(0.05)
        raise TimeoutError("No advancing M3Sync heartbeat")

    def reset(self):
        if hasattr(self, "folder"):
            raise RuntimeError("Reconnect to resync. Remote reset disabled.")
        super().reset()

    def _poll(self):
        try:
            frame = decode((self.folder / "state.csv").read_text("ascii"))
        except (FileNotFoundError, PermissionError):
            frame = None
        now = time.monotonic()
        if not frame or frame[0] == self.seq:
            # RC+ virtual Go may delay the publisher for several seconds.
            timeout = 10 if self.status == "moving" or self.phase == 1 else 2
            if now - self.seen > timeout:
                raise TimeoutError("M3Sync heartbeat lost")
            return False
        seq, ack, phase, q, pose = frame
        if seq < self.seq or ack < self.ack or phase == 3:
            raise RuntimeError("M3Sync restarted or closed")
        self.data.qpos[:] = self._angles(q)
        self.data.ctrl[:] = self.data.qpos
        self.data.time = now - self.began
        mj.mj_forward(self.model, self.data)
        xyz, rot = transform(self.data)
        self.mm = float(np.linalg.norm(xyz - pose[:3]))
        self.deg = float(
            np.degrees(
                (
                    rot.inv() * Rotation.from_euler("ZYX", pose[3:], degrees=True)
                ).magnitude()
            )
        )
        self.seq, self.ack, self.phase, self.src_pose, self.seen = (
            seq,
            ack,
            phase,
            pose.tolist(),
            now,
        )
        # Agl and Here are read sequentially while moving.
        if phase != 1 and (self.mm > 0.1 or self.deg > 0.05):
            raise RuntimeError("Tool 0 feedback inconsistent with joints")
        return True

    def _release(self):
        if self.payload is not None:
            try:
                if self.request.read_bytes() == self.payload:
                    self.request.unlink()
            except FileNotFoundError:
                pass
            except OSError as exc:
                self.status, self.reason = "fault", f"Check request.csv: {exc}"
                return
            self.payload = None

    def _send(self, kind, q):
        if self.backend != "virtual":
            raise RuntimeError("Read-only mirror")
        self.expected = self.ack + 1
        values = ",".join(f"{v:.7f}" for v in q)
        payload = f"{self.expected},{self.seq},{kind},{values}\r\n".encode()
        # Windows rename fails if another writer already owns the slot.
        with NamedTemporaryFile(dir=self.folder, delete=False) as tmp:
            tmp.write(payload)
        path = Path(tmp.name)
        try:
            if self.request.exists():
                raise FileExistsError("Busy request slot")
            path.rename(self.request)
            self.payload = payload
        finally:
            path.unlink(missing_ok=True)
        self.deadline = time.monotonic() + 60

    def move_joints(self, joints, **limits):
        if self.backend != "virtual" or self.status not in ("idle", "done"):
            raise RuntimeError("Read-only, busy or disconnected")
        if limits:
            raise ValueError("RC+ uses fixed Speed 10 / Accel 10")
        self.step()
        if self.phase == 1 or self.status == "fault":
            raise RuntimeError(self.reason or "RC+ busy")
        super().move_joints(joints)
        try:
            self._send(1, np.degrees(self.target))
        except OSError as exc:
            self.status, self.reason = "fault", str(exc)
            raise RuntimeError(self.reason) from exc

    def step(self):
        if self.status in ("fault", "stopped"):
            return
        try:
            fresh = self._poll()
            if self.status != "moving":
                return
            if time.monotonic() > self.deadline:
                raise TimeoutError("RC+ timeout")
            if not fresh or self.ack < self.expected:
                return
            if self.ack != self.expected or self.phase not in (1, 2):
                raise RuntimeError("RC+ rejected request or unexpected acknowledgement")
            if self.phase == 2:
                if np.max(abs(np.degrees(self.data.qpos - self.target))) > 0.01:
                    raise RuntimeError("RC+ endpoint mismatch")
                self.status, self.index = "done", self.count
                self._release()
        except (ValueError, RuntimeError, OSError) as exc:
            self.status, self.reason = "fault", str(exc)
            self._release()

    def stop(self):
        self.status, self.reason = (
            "stopped",
            "Local link stopped. Stop active motion in RC+.",
        )
        self._release()

    def run(self, observe=None):
        while self.status == "moving":
            time.sleep(0.04)
            self.step()
            if observe:
                observe(self.state())
        return self.state()

    def state(self):
        return dict(
            super().state(),
            backend=self.backend,
            sequence=self.seq,
            ack=self.ack,
            phase=self.phase,
            rc_tool0_mm_deg=self.src_pose,
            error_mm=self.mm,
            error_deg=self.deg,
            age_s=time.monotonic() - self.seen,
            speed_deg_s=None,
            peak_speed=None,
            peak_accel=None,
            reference_deg=None,
        )
