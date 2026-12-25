"""Local MuJoCo only. Public units: degrees, millimetres, seconds."""

import math
import warnings
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

if __package__:
    from .model_assets import HERE, description
else:
    from model_assets import HERE, description


def six(values):
    v = np.asarray(values, dtype=float)
    if v.shape != (6,) or not np.isfinite(v).all():
        raise ValueError("Expected six finite numbers")
    return v


def split_elbow(xml, assets, lite):
    # A single convex hull fills the opening between the two cheeks of link_2.
    root = ET.fromstring(xml)
    arm = root.find("link[@name='link_2']")
    for old in arm.findall("collision"):
        arm.remove(old)
    if lite:
        for x, z, width, height in [
            (0, 0.04, 0.13, 0.2),
            (-0.08, 0.19, 0.04, 0.22),
            (0.08, 0.19, 0.04, 0.22),
        ]:
            part = ET.SubElement(arm, "collision")
            ET.SubElement(part, "origin", xyz=f"{x} 0 {z}")
            ET.SubElement(
                ET.SubElement(part, "geometry"), "box", size=f"{width} .106 {height}"
            )
    else:
        file = arm.find("visual/geometry/mesh").get("filename")
        dtype = [("normal", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")]
        faces = np.frombuffer(assets[file], dtype=dtype, offset=84)["v"]
        upper = faces[:, :, 2].max(axis=1) > 0.14
        left = faces[:, :, 0].mean(axis=1) < 0
        for i, mask in enumerate([~upper, upper & left, upper & ~left]):
            points = np.unique(faces[mask].reshape(-1, 3), axis=0)
            hull = ConvexHull(points)
            triangles = points[hull.simplices]
            normals = np.cross(
                triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0]
            )
            flip = (normals * hull.equations[:, :3]).sum(axis=1) < 0
            triangles[flip] = triangles[flip, ::-1]
            mesh = np.zeros(len(triangles), dtype=dtype)
            mesh["v"] = triangles
            mesh["normal"] = hull.equations[:, :3]
            name = f"elbow{i}.stl"
            assets[name] = bytes(80) + len(mesh).to_bytes(4, "little") + mesh.tobytes()
            part = ET.SubElement(arm, "collision")
            ET.SubElement(ET.SubElement(part, "geometry"), "mesh", filename=name)
    return ET.tostring(root, encoding="unicode")


def build(lite):
    file = HERE / ("epson_c4_a601s_lite.urdf" if lite else "epson_c4_a601s.urdf")
    xml, assets = description(file)
    xml = split_elbow(xml, assets, lite)
    spec = mj.MjSpec.from_string(xml, assets=assets)
    spec.option.timestep = 0.002
    spec.option.integrator = mj.mjtIntegrator.mjINT_IMPLICITFAST
    spec.visual.global_.offwidth = 960
    spec.visual.global_.offheight = 800
    # Reference tabletop at z=0. Fixed base shares the world body's weld.
    spec.worldbody.add_geom(
        name="table",
        type=mj.mjtGeom.mjGEOM_BOX,
        group=2,
        pos=[0, 0, -0.02],
        size=[0.75, 0.75, 0.02],
        rgba=[0.38, 0.46, 0.52, 1],
    )
    # Numerical armatures and PD gains are simulation settings, not Epson data.
    for i, inertia in enumerate([0.35, 0.38, 0.13, 0.015, 0.007, 0.003], 1):
        name = f"joint_{i}"
        joint = spec.joint(name)
        joint.armature = inertia
        act = spec.add_actuator(
            name=f"drive_{i}", target=name, trntype=mj.mjtTrn.mjTRN_JOINT
        )
        act.set_to_position(kp=9000 * inertia, kv=260 * inertia, inheritrange=True)
    model = spec.compile()
    model.vis.headlight.ambient[:] = [0.42, 0.45, 0.49]
    model.vis.headlight.diffuse[:] = [0.62, 0.61, 0.59]
    model.vis.headlight.specular[:] = [0.18, 0.18, 0.18]
    if model.nu != 6 or model.nq != 6:
        raise ValueError("Six joint model required")
    for i in range(6):
        if model.actuator_trnid[i, 0] != i or model.joint(i).name != f"joint_{i + 1}":
            raise ValueError("Unexpected actuator order")
    return model


def transform(data):
    body = data.body("tool0")
    return body.xpos.copy() * 1000, Rotation.from_matrix(body.xmat.reshape(3, 3))


def pose(data):
    xyz, rot = transform(data)
    with warnings.catch_warnings():
        warnings.filterwarnings("ignore", message="Gimbal lock detected.*")
        return np.r_[xyz, rot.as_euler("ZYX", degrees=True)].tolist()


class C4Sim:
    backend = "sim"

    def __init__(self, lite=None):
        self.lite = (
            not (HERE / "epson_c4_a601s.urdf").exists() if lite is None else lite
        )
        self.model = build(self.lite)
        self.data = mj.MjData(self.model)
        self.probe = mj.MjData(self.model)
        self.dt = self.model.opt.timestep
        self.limits = np.degrees(self.model.jnt_range)
        self.reset()

    def reset(self):
        mj.mj_resetData(self.model, self.data)
        mj.mj_forward(self.model, self.data)
        self.status = "idle"
        self.reason = ""
        self.index = self.count = 0
        self.start = self.target = np.zeros(6)
        self.peak_speed = self.peak_accel = 0.0

    def _angles(self, q):
        q = six(q)
        if np.any(q < self.limits[:, 0] - 1e-9) or np.any(q > self.limits[:, 1] + 1e-9):
            raise ValueError("Joint limit exceeded")
        return np.radians(q)

    def _at(self, q):
        self.probe.qpos[:] = q
        mj.mj_forward(self.model, self.probe)
        return self.probe

    def fk(self, joints):
        return pose(self._at(self._angles(joints)))

    def _contacts(self, data):
        def name(g):
            body = self.model.geom_bodyid[g]
            return self.model.body(body).name if body else self.model.geom(g).name

        return sorted(
            {
                tuple(sorted(name(g) for g in c.geom))
                for c in data.contact
                if c.dist <= 0
            }
        )

    def collisions(self, joints):
        return self._contacts(self._at(self._angles(joints)))

    def ik(self, xyzuvw):
        goal = six(xyzuvw)
        desired = Rotation.from_euler("ZYX", goal[3:], degrees=True)
        wrist = goal[:3] - 65 * desired.as_matrix()[:, 2]
        if np.hypot(*wrist[:2]) > 600.001 or abs(wrist[2] - 320) > 500.001:
            raise ValueError("Unreachable wrist position")

        def residual(q):
            self.probe.qpos[:] = q
            mj.mj_kinematics(self.model, self.probe)
            xyz, rot = transform(self.probe)
            return np.r_[(xyz - goal[:3]) / 100, (desired.inv() * rot).as_rotvec()]

        yaw = np.degrees(np.arctan2(-wrist[0], wrist[1]))
        # Near the base the wrist may only be reachable across the shoulder.
        # Face away from the wrist and fold J3 back over the base.
        opposite = yaw - 180 if yaw >= 0 else yaw + 180
        seeds = [
            self.data.qpos.copy(),
            *[
                np.radians([yaw, b, c, d, e, f])
                for b, c, d, e, f in [
                    (-45, 0, 0, -45, 0),
                    (-60, 40, 90, 45, -90),
                    (-70, 90, -90, -60, 90),
                    (10, -25, 0, 60, 0),
                    (-100, 150, 0, 60, 0),
                ]
            ],
            np.radians([opposite, 40, 190, 0, 40, -opposite]),
            np.radians([opposite, 40, 190, 180, -40, -yaw]),
        ]
        lo, hi = self.model.jnt_range.T
        for seed in seeds:
            result = least_squares(
                residual,
                np.clip(seed, lo, hi),
                bounds=(lo, hi),
                max_nfev=150,
                gtol=1e-11,
            )
            r = result.fun
            if (
                np.linalg.norm(r[:3]) < 0.0001
                and np.linalg.norm(r[3:]) < 0.0001
                and not self._contacts(self._at(result.x))
            ):
                return np.degrees(result.x).tolist()
        raise ValueError("No collision-free IK solution found for these seeds")

    def move_pose(self, xyzuvw, **limits):
        """Tool 0 endpoint via IK and synchronized joint interpolation."""
        return self.move_joints(self.ik(xyzuvw), **limits)

    def move_joints(self, joints, speed=40.0, accel=100.0):
        if self.status not in ("idle", "done"):
            raise RuntimeError("Busy or faulted. Finish, stop or reset before moving.")
        end = self._angles(joints)
        if not (0.01 <= speed <= 120 and 0.01 <= accel <= 500):
            raise ValueError("Simulation limits: speed 0.01~120, accel 0.01~500")
        start = self.data.qpos.copy()
        distance = float(np.max(np.abs(np.degrees(end - start))))
        # Max first and second derivatives of the normalized minimum-jerk polynomial.
        # Allow 5 percent time margin for servo transients.
        duration = 1.05 * max(
            0.2, 1.875 * distance / speed, math.sqrt(5.774 * distance / accel)
        )
        if duration > 120:
            raise ValueError("Trajectory longer than 120 s")
        for q in np.linspace(start, end, max(2, math.ceil(distance / 0.25) + 1)):
            hits = self._contacts(self._at(q))
            if hits:
                raise ValueError(f"Predicted contact {hits}")
        self.count = math.ceil(duration / self.dt)
        self.index = 0
        self.start, self.target = start, end
        self.status, self.reason = "moving", ""
        self.peak_speed = self.peak_accel = 0.0
        return self.count * self.dt

    def stop(self):
        if self.status == "moving":
            self.status = "stopped"
            self.reason = "Simulation frozen. Reset to return to zero."

    def step(self):
        if self.status != "moving":
            return
        d = self.data
        self.index += 1
        t = min(1.0, self.index / self.count)
        s = t**3 * (10 + t * (-15 + 6 * t))
        d.ctrl[:] = self.start + s * (self.target - self.start)
        # Feed forward the velocity reference to the damping term. Use the
        # interval midpoint so the implicit velocity update follows the ramp.
        u = min(1.0, (self.index - 0.5) / self.count)
        velocity = (self.target - self.start) * (
            30 * u * u * (1 - u) ** 2 / (self.count * self.dt)
        )
        d.qfrc_applied[:] = d.qfrc_bias - self.model.actuator_biasprm[:, 2] * velocity
        prev = d.qvel.copy()
        before = d.time
        mj.mj_step(self.model, d)
        mj.mj_forward(self.model, d)
        self.peak_speed = max(self.peak_speed, float(np.max(abs(np.degrees(d.qvel)))))
        self.peak_accel = max(
            self.peak_accel, float(np.max(abs(np.degrees(d.qvel - prev))) / self.dt)
        )
        hits = self._contacts(d)
        if not np.isfinite(np.r_[d.qpos, d.qvel]).all() or d.time <= before:
            self.reason = "Unstable integration"
        elif hits:
            self.reason = f"Contact {hits}"
        elif np.any(d.qpos < self.model.jnt_range[:, 0] - 1e-6) or np.any(
            d.qpos > self.model.jnt_range[:, 1] + 1e-6
        ):
            self.reason = "Measured joint limit exceeded"
        elif self.index >= self.count:
            if max(abs(d.qpos - self.target)) < 1e-5 and max(abs(d.qvel)) < 1e-4:
                self.status = "done"
            elif (self.index - self.count) * self.dt > 2:
                self.reason = "Tracking timeout"
        if self.reason:
            self.status = "fault"

    def run(self, observe=None):
        while self.status == "moving":
            self.step()
            if observe:
                observe(self.state())
        return self.state()

    def state(self):
        d = self.data
        return {
            "backend": self.backend,
            "status": self.status,
            "reason": self.reason,
            "time_s": d.time,
            "joints_deg": np.degrees(d.qpos).tolist(),
            "speed_deg_s": np.degrees(d.qvel).tolist(),
            "reference_deg": np.degrees(d.ctrl).tolist(),
            "target_deg": np.degrees(self.target).tolist(),
            "tool0_mm_deg": pose(d),
            "contacts": self._contacts(d),
            "peak_speed": self.peak_speed,
            "peak_accel": self.peak_accel,
            "progress": min(1.0, self.index / max(1, self.count)),
            "lite": self.lite,
        }
