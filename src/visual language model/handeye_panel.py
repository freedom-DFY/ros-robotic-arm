"""阶段一 05，固定板手眼配对。只订阅图像和状态，不提供运动操作。"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import tkinter as tk
from tkinter import ttk

import cv2
import numpy as np
from PIL import Image, ImageTk

from arm6_ros2.config import load_parameters
from arm6_ros2.model import ArmModel
from check_pose_pairs import review
from d435i_probe import Camera, OUTPUT, burst, timestamp, write_json
from pair_board import detect_grid, pair

CONFIG = Path(__file__).resolve().parents[1] / "arm6_ros2/config/arm6_calibration.yaml"


def selected(session, group):
    return sorted((session / group).glob("*.json"))


def angle(a, b):
    r = np.array(a)[:3, :3].T @ np.array(b)[:3, :3]
    return float(np.degrees(np.arccos(np.clip((np.trace(r)-1)/2, -1, 1))))


def qualify(folder, session, *, origin_uv=None, top_left_uv=None, bottom_left_uv=None,
            omit_last_col=False):
    report = review(folder, ArmModel(load_parameters(CONFIG)))
    if max(report["arm_range_rad"]) > .0062 or report["gap_range_mm"] > .25:
        raise ValueError("关节或夹爪仍在变化，请停稳后重采")
    if report["max_fk_matrix_element_error"] > 1e-6:
        raise ValueError("正运动学不一致，请检查控制器参数")
    if abs(report["first"]["dt_ms"]) > 20 or report["max_abs_dt_ms"] > 40 or report["unique_pose_stamps"] < 45:
        raise ValueError("位姿时间差过大或反馈不足，请重采")
    record = pair(folder, origin_uv, top_left_uv, bottom_left_uv, omit_last_col=omit_last_col)
    last = detect_grid(folder / "last/color.png", top_left_uv, bottom_left_uv)
    if record.get("grid_reversed_180"):
        last = last[::-1, ::-1]
    if bottom_left_uv is not None:
        last = last[:-1]
    elif top_left_uv is None:
        last = last[1:-1]
    end_uv = last[:, :record.get("fit_columns", 8)].reshape(-1, 2)
    drift = np.linalg.norm(end_uv - np.array(record["uv_px"]), axis=1)
    if np.percentile(drift, 95) > 1.5:
        raise ValueError("首尾图角点位移过大，请检查静止性和棋盘方向")
    distances = []
    for p in selected(session, "fit") + selected(session, "reference") + selected(session, "validation"):
        prev = json.loads(p.read_text())
        distances.append(angle(record["T_B_E_m"], prev["T_B_E_m"]))
    record.update(source=str(folder.relative_to(OUTPUT)), drift_p95_px=float(np.percentile(drift, 95)),
                  nearest_angle_deg=min(distances, default=None))
    if distances and min(distances) < 2:
        raise ValueError(f"与已有腕姿只差 {min(distances):.2f}°，本组未计入。请在安全范围内换角度。")
    return record


def capture(session):
    import rclpy
    node = rclpy.create_node("handeye_readonly")
    try:
        folder = burst(node, Camera(node, "/camera/camera", False), session / "raw")
        return qualify(folder, session)
    except SystemExit as exc:
        raise ValueError(str(exc)) from exc
    finally:
        node.destroy_node()


class Panel:
    def __init__(self, root, session, worker):
        self.root, self.session, self.worker = root, session, worker
        self.new_board = (session / "reference").is_dir()
        self.pending = None
        root.title("D435i · 手眼标定采集 · 只读")
        box = ttk.Frame(root, padding=10)
        box.pack()
        self.counts = tk.StringVar()
        ttk.Label(box, textvariable=self.counts, font=("", 12, "bold")).pack(anchor="w")
        ttk.Label(box, text="下图为采集快照。实时视野请看腕部视觉窗口。固定棋盘与底座，换腕姿后停稳再采。").pack(anchor="w")
        self.canvas = tk.Canvas(box, width=640, height=480, bg="#202a33", highlightthickness=0)
        self.canvas.pack(pady=6)
        self.msg = tk.StringVar(value="等待第一组。确认棋盘朝向与原点后再收录。")
        ttk.Label(box, textvariable=self.msg, wraplength=630, width=75).pack(anchor="w")
        buttons = ttk.Frame(box)
        buttons.pack(fill="x", pady=6)
        self.take = ttk.Button(buttons, text="采集 60 帧", command=self.start)
        self.take.pack(side="left")
        first_group = "reference" if self.new_board else "fit"
        self.fit = ttk.Button(buttons, text="确认原点 · 存新参考" if self.new_board else "确认原点 · 存标定组",
                              command=lambda: self.save(first_group))
        self.val = ttk.Button(buttons, text="确认原点 · 存验证组", command=lambda: self.save("validation"))
        self.skip = ttk.Button(buttons, text="不收录", command=self.discard)
        for button in [self.fit, self.val, self.skip]:
            button.pack(side="left", padx=4)
        ttk.Label(box, text="青圈为从左第 4 列、从下第 7 行内角点。红 X 向右，绿 Y 向下。方向不符请勿收录。").pack(anchor="w")
        self.update()
        saved = selected(session, first_group) + selected(session, "validation")
        if saved:
            self.show(json.loads(saved[-1].read_text()))
            self.msg.set("已载入本次固定板记录。请保持板和底座不动，再采不同腕姿。")
        self.saved = saved
        if self.new_board:
            root.after(1000, self.refresh_saved)

    def refresh_saved(self):
        """同步同一会话中由只读采集脚本复核并收录的姿态。"""
        try:
            saved = selected(self.session, "reference") + selected(self.session, "validation")
            if saved and saved != self.saved and not self.pending and not self.take.instate(["disabled"]):
                self.show(json.loads(saved[-1].read_text()))
                self.saved = saved
                self.update()
                self.msg.set("已同步最新记录。请保持棋盘与底座固定。")
        except (OSError, json.JSONDecodeError):
            pass  # 文件可能仍在写入，下一次刷新时重试。
        finally:
            self.root.after(1000, self.refresh_saved)

    def update(self):
        n = len(selected(self.session, "reference" if self.new_board else "fit"))
        v = len(selected(self.session, "validation"))
        label = f"步骤 06    新棋盘参考 {n} / 1" if self.new_board else f"步骤 05    标定 {n} / 15–25"
        self.counts.set(f"{label}    留出验证 {v} / 5")
        can_fit = n < (1 if self.new_board else 25)
        can_validate = v < 5 and (not self.new_board or n == 1)
        self.take.configure(state="disabled" if self.pending or not (can_fit or can_validate) else "normal")
        for button, allowed in [(self.fit, can_fit), (self.val, can_validate), (self.skip, True)]:
            button.configure(state="normal" if self.pending and allowed else "disabled")

    def show(self, rec):
        self.canvas.delete("all")
        with Image.open(OUTPUT / rec["source"] / "color.png") as im:
            self.photo = ImageTk.PhotoImage(im)
        self.canvas.create_image(0, 0, anchor="nw", image=self.photo)
        pts = np.array(rec["uv_px"]).reshape(-1, rec.get("fit_columns", 8), 2)
        for u, v in pts.reshape(-1, 2):
            self.canvas.create_oval(u-2,v-2,u+2,v+2,outline="#00ffff")
        u, v = rec["origin_uv"]
        row = int(np.argmin(np.linalg.norm(pts[:, 3] - [u, v], axis=1)))
        for end, color in [(pts[row, 5], "#ff352d"), (pts[min(row+2, len(pts)-1), 3], "#28ff58")]:
            self.canvas.create_line(u,v,*end,fill=color,width=3,arrow=tk.LAST)
        self.canvas.create_oval(u-7,v-7,u+7,v+7,outline="#00ffff",width=3)

    def start(self):
        self.take.configure(state="disabled")
        self.msg.set("正在接收图像和机械臂反馈，请保持静止…")
        self.future = self.worker.submit(capture, self.session)
        self.root.after(100, self.poll)

    def poll(self):
        if not self.future.done():
            self.root.after(100, self.poll)
            return
        try:
            rec = self.future.result()
            self.show(rec)
            self.pending = rec
            nearest = rec["nearest_angle_deg"]
            self.msg.set(f'重投影 {rec["rms_px"]:.2f} px    配对 {rec["dt_ms"]:+.1f} ms    ' +
                         (f'最近腕姿差 {nearest:.1f}°' if nearest is not None else "首组") +
                         "    请核对青圈和轴向。")
        except Exception as exc:
            self.canvas.delete("all")
            self.msg.set(f"本次未收录。{exc}")
        self.update()

    def discard(self):
        self.pending = None
        self.msg.set("未计入样本，已保留原始观测。")
        self.update()

    def save(self, group):
        if not self.pending:
            return
        save_record(self.session, group, self.pending)
        self.pending = None
        self.msg.set("已单独存档。请保持板和底座不动，在安全范围内调整腕姿。")
        self.update()


def save_record(session, group, rec):
    if (session / "reference").is_dir():
        refs = selected(session, "reference")
        vals = selected(session, "validation")
        if group == "reference" and (refs or vals):
            raise ValueError("本次会话已有参考，不能重复收录")
        if group == "validation" and (len(refs) != 1 or len(vals) >= 5):
            raise ValueError("请先存一组参考，验证姿态最多 5 组")
        if group not in ("reference", "validation"):
            raise ValueError("新板位会话仅收录参考和验证组")
    dest = session / group / (str(rec["image_ns"]) + ".json")
    dest.parent.mkdir(parents=True, exist_ok=True)
    with dest.open("x") as f:
        json.dump(rec, f, indent=2, ensure_ascii=False, allow_nan=False)


if __name__ == "__main__":
    import rclpy
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--session", type=Path, default=OUTPUT / ("handeye_" + timestamp()))
    parser.add_argument("--new-board", action="store_true", help="新板位，先留 1 组参考，再采 5 组验证")
    args = parser.parse_args()
    session = args.session.resolve()
    if not session.is_relative_to(OUTPUT):
        parser.error("会话请放在 camera_runs 目录内")
    session.mkdir(parents=True, exist_ok=True)
    if args.new_board:
        if selected(session, "fit") or (selected(session, "validation") and not selected(session, "reference")):
            parser.error("请为新板位使用单独的会话目录")
        (session / "reference").mkdir(exist_ok=True)
    print(session, flush=True)
    rclpy.init(args=[])
    try:
        with ThreadPoolExecutor(max_workers=1) as worker:
            root = tk.Tk()
            Panel(root, session, worker)
            root.mainloop()
    finally:
        rclpy.try_shutdown()
