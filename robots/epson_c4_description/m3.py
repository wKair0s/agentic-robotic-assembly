"""Standalone M3 simulation, desktop controls and headless replay."""

import argparse
import csv
import json
import time
from pathlib import Path

import mujoco as mj
import numpy as np

if __package__:
    from .controllers import controller
else:
    from controllers import controller


def samples(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = [
            [float(row[f"J{i}"]) for i in range(1, 7)] for row in csv.DictReader(stream)
        ]
    if not rows or not np.isfinite(rows).all():
        raise ValueError("Invalid joint replay")
    return rows


def replay(robot, rows, report):
    """Replay waypoints with a stop at each one and log the measured state."""
    with report.open("x", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            [
                "waypoint",
                "time_s",
                "status",
                *[f"J{i}" for i in range(1, 7)],
                *"XYZUVW",
                *[f"ref{i}" for i in range(1, 7)],
                "contacts",
                "reason",
            ]
        )
        for i, q in enumerate(rows, 1):
            robot.move_joints(q)

            def record(s, i=i):
                writer.writerow(
                    [
                        i,
                        s["time_s"],
                        s["status"],
                        *s["joints_deg"],
                        *s["tool0_mm_deg"],
                        *s["reference_deg"],
                        json.dumps(s["contacts"]),
                        s["reason"],
                    ]
                )

            state = robot.run(record)
            print(
                i,
                state["status"],
                np.round(state["tool0_mm_deg"], 4),
                "peak deg/s, deg/s^2",
                round(state["peak_speed"], 3),
                round(state["peak_accel"], 3),
            )
            if state["status"] != "done":
                raise RuntimeError(state["reason"])


def desktop(robot, smoke=None):
    import copy
    import tkinter as tk
    from collections import deque
    from tkinter import filedialog

    import mujoco.viewer

    remote = robot.backend != "sim"

    window = tk.Tk()
    window.title("C4-A601S  /  " + robot.backend)
    bg, ink, muted, accent = "#edf3f7", "#142f42", "#446375", "#007b77"
    window.configure(bg=bg)
    window.geometry("+20+30")
    panel = tk.Frame(window, bg="white", padx=18, pady=12)
    panel.pack(side="right", fill="y")

    def label(parent, text, size=10, color=ink, **kw):
        obj = tk.Label(
            parent,
            text=text,
            bg=parent["bg"],
            fg=color,
            anchor="w",
            font=("Microsoft YaHei UI", size),
            **kw,
        )
        obj.pack(fill="x", pady=2)
        return obj

    def line(parent):
        frame = tk.Frame(parent, bg=parent["bg"])
        frame.pack(fill="x", pady=3)
        return frame

    def button(parent, title, cb, color="#e4edf3", fg=ink):
        tk.Button(
            parent,
            text=title,
            command=cb,
            bg=color,
            fg=fg,
            relief="flat",
            font=("Microsoft YaHei UI", 10),
            pady=5,
            cursor="hand2",
        ).pack(side="left", expand=True, fill="x", padx=2)

    label(panel, "C4-A601S   /   " + robot.backend.upper(), 14, accent)
    pose_label = label(panel, "", 10)
    stats = label(panel, "", 9, muted)
    label(panel, "关节目标与实测角度", 14)
    label(panel, "输入目标角度 °                            当前角度 °", 10, muted)
    inputs, outputs = [], []

    def entry(parent, value, width):
        e = tk.Entry(
            parent,
            width=width,
            justify="center",
            font=("Consolas", 11),
            bg="#eff5f8",
            fg=ink,
            relief="flat",
        )
        e.insert(0, str(value))
        e.pack(side="left", padx=4, ipady=3, expand=True)
        return e

    for j, limits in enumerate(robot.limits):
        row = line(panel)
        tk.Label(row, text=f"J{j + 1}", bg="white", fg=accent, width=3).pack(
            side="left"
        )
        inputs.append(entry(row, round(robot.state()["joints_deg"][j], 4), 8))
        tk.Label(
            row,
            text=f"{limits[0]:.0f} ~ {limits[1]:.0f}",
            bg="white",
            fg=muted,
            width=11,
        ).pack(side="left")
        o = tk.Label(row, width=9, bg="white", font=("Consolas", 11), fg=ink)
        o.pack(side="right")
        outputs.append(o)
    label(panel, "Tool 0 目标位姿", 12)
    pose_fields = []
    for group, defaults in [("XYZ", [0, 415, 255]), ("UVW", [90, 0, 180])]:
        row = line(panel)
        for k, value in zip(group, defaults):
            tk.Label(row, text=k, bg="white", fg=muted).pack(side="left")
            pose_fields.append(entry(row, value, 7))
    label(panel, "XYZ 用 mm，UVW 用 °。按关节轨迹到达终点。", 9, muted)
    row = line(panel)
    for title, default in [("速度 °/s", 40), ("加速度 °/s²", 100)]:
        tk.Label(row, text=title, bg="white", fg=muted).pack(side="left")
        e = entry(row, default, 5)
        if default == 40:
            speed = e
        else:
            accel = e
    if remote:
        row.pack_forget()
        label(
            panel,
            "RC+ 低功率 · Speed 10 · Accel 10"
            if robot.backend == "virtual"
            else "只读镜像",
            9,
            muted,
        )
    pending = deque()
    path = deque(maxlen=220)
    message = tk.StringVar(value="就绪  ·  无硬件连接")

    def issue(q, cart=False):
        try:
            fn = robot.move_pose if cart else robot.move_joints
            fn(
                q,
                **(
                    {}
                    if remote
                    else {"speed": float(speed.get()), "accel": float(accel.get())}
                ),
            )
            message.set("执行中，等待到位后再发下一条指令")
        except (RuntimeError, ValueError) as exc:
            pending.clear()
            message.set(f"本次未执行 · {exc}")

    def start(rows):
        if robot.status == "moving":
            return
        pending.clear()
        pending.extend(rows)
        issue(pending.popleft())

    def import_csv():
        if robot.status == "moving":
            return
        file = filedialog.askopenfilename(filetypes=[("CSV / RC+", "*.csv *.txt")])
        if file:
            try:
                start(samples(Path(file)))
            except (OSError, ValueError, KeyError, TypeError) as exc:
                message.set(str(exc))

    def reset():
        pending.clear()
        path.clear()
        robot.reset()
        message.set("已复位至全零")

    def stop():
        pending.clear()
        robot.stop()
        message.set(
            "已断开。正在执行的运动请在 RC+ 停止。"
            if remote
            else "仿真冻结，复位后继续"
        )

    row = line(panel)
    button(row, "关节运动", lambda: issue([e.get() for e in inputs]), accent, "white")
    button(
        row,
        "位姿运动",
        lambda: issue([e.get() for e in pose_fields], True),
        accent,
        "white",
    )
    if robot.backend == "mirror":
        row.pack_forget()
    row = line(panel)
    demo = [[0, -45, 0, 0, -45, 0], [20, -25, 15, 30, -40, 50], [0] * 6]
    if not remote:
        button(row, "演示", lambda: start(demo))
        button(row, "回放 CSV", import_csv)
        button(row, "复位", reset)
    button(row, "断开本地同步" if remote else "停止", stop, "#ba3e32", "white")
    state_text = label(panel, "", 11, accent)
    tk.Label(
        panel,
        textvariable=message,
        bg="white",
        fg=muted,
        justify="left",
        anchor="w",
        wraplength=292,
        font=("Microsoft YaHei UI", 10),
    ).pack(fill="x")
    model = copy.copy(robot.model)
    display = mj.MjData(model)
    viewer = mujoco.viewer.launch_passive(
        model, display, show_left_ui=False, show_right_ui=False
    )
    with viewer.lock():
        cam = viewer.cam
        cam.lookat[:] = [0, 0.135, 0.32]
        cam.distance, cam.azimuth, cam.elevation = 1.25, -27, -21
        viewer.opt.geomgroup[0] = 0
    last = time.perf_counter()
    updated = last
    frames = 0
    fps = 0
    errors = []

    def tick():
        nonlocal last, frames, updated, fps
        if not viewer.is_running():
            window.destroy()
            return
        now = time.perf_counter()
        if remote and robot.status != "moving":
            robot.step()
            if robot.status == "fault":
                message.set(robot.reason)

        steps = min(80, int((now - last) / robot.dt))
        last = now if steps == 80 else last + steps * robot.dt
        if robot.status == "moving":
            for _ in range(1 if remote else steps):
                robot.step()
                if robot.status != "moving":
                    break
            if robot.status == "done":
                if pending:
                    issue(pending.popleft())
                else:
                    message.set("已到位")
            if robot.status == "fault":
                pending.clear()
                message.set(robot.reason)
            path.append(robot.data.body("tool0").xpos.copy())
        s = robot.state()
        for o, q in zip(outputs, s["joints_deg"]):
            o.config(text=f"{q:8.3f}")
        pose_label.config(
            text="XYZ   {:.2f}   {:.2f}   {:.2f}   mm\nUVW   {:.2f}   {:.2f}   {:.2f} °".format(
                *s["tool0_mm_deg"]
            )
        )
        frames += 1
        if now - updated >= 1:
            fps = frames / (now - updated)
            frames, updated = 0, now
        if remote:
            stats.config(
                text=f"RC+ #{s['sequence']}  ACK {s['ack']}   数据年龄 {s['age_s']:.1f} s\nΔ {s['error_mm']:.4f} mm / {s['error_deg']:.4f}°"
            )
        else:
            stats.config(
                text=f"{s['time_s']:.2f} s   {s['peak_speed']:.1f} °/s    {s['peak_accel']:.1f} °/s²   {fps:.0f} FPS"
            )
        rejected = s["status"] in ("idle", "done") and message.get().startswith(
            "本次未执行"
        )
        status = (
            "目标被拒绝" if rejected else f"{s['status'].upper()}   {s['progress']:.0%}"
        )
        state_text.config(
            text=f"{status}      接触对 {len(s['contacts'])}    排队 {len(pending)}",
            fg="#ba3e32" if rejected else accent,
        )
        with viewer.lock():
            display.qpos[:] = robot.data.qpos
            display.qvel[:] = robot.data.qvel
            display.ctrl[:] = robot.data.ctrl
            display.time = robot.data.time
            mj.mj_forward(model, display)
            scene = viewer.user_scn
            scene.ngeom = 0
            for p in path:
                if scene.ngeom >= scene.maxgeom:
                    break
                mj.mjv_initGeom(
                    scene.geoms[scene.ngeom],
                    mj.mjtGeom.mjGEOM_SPHERE,
                    np.array([0.004] * 3),
                    p,
                    np.eye(3).ravel(),
                    np.array([0.04, 0.86, 0.77, 1], dtype="f"),
                )
                scene.ngeom += 1
        viewer.sync()
        if smoke and robot.status in ("done", "fault"):
            from PIL import Image

            with mj.Renderer(model, height=640, width=880) as renderer:
                renderer.update_scene(display, camera=cam, scene_option=viewer.opt)
                Image.fromarray(renderer.render()).save(smoke)
            print("GUI", robot.status, robot.reason, "fps", fps)
            window.destroy()
            return
        window.after(40 if remote else 12, tick)

    def fail(cls, exc, tb):
        errors.append(exc)
        window.destroy()

    window.report_callback_exception = fail
    window.update_idletasks()
    if smoke:
        issue([0, 415, 255, 90, 0, 180], True)
        if robot.status != "moving":
            raise RuntimeError(message.get())
    try:
        window.after(1, tick)
        window.mainloop()
    finally:
        viewer.close()
        if remote:
            robot.stop()
    if errors:
        raise errors[0]
    if smoke and robot.status != "done":
        raise RuntimeError("GUI test did not reach target")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--lite", action="store_true", default=None)
    ap.add_argument("--replay", type=Path)
    ap.add_argument("--report", type=Path)
    ap.add_argument("--smoke", type=Path)
    ap.add_argument("--backend", choices=["sim", "mirror", "virtual"], default="sim")
    ap.add_argument("--exchange", type=Path)
    args = ap.parse_args()
    if args.backend != "sim" and (args.smoke or args.replay or not args.exchange):
        ap.error("Remote requires --exchange and disallows automated replay/smoke")
    sim = controller(args.backend, args.exchange, args.lite)
    if args.replay:
        if not args.report:
            ap.error("--replay requires --report")
        replay(sim, samples(args.replay), args.report)
    else:
        desktop(sim, args.smoke)
