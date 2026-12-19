"""D435i 无运动控制的点选和静态测量面板。"""
import csv
import math
import threading
import time
import tkinter as tk
from tkinter import ttk

import cv2
import numpy as np
from PIL import Image, ImageTk
import rclpy

from d435i_probe import SAMPLES, append_csv, sample, statistics, timestamp, valid_depth, write_json


def number(x):
    return "—" if x is None else f"{x:.2f}"


def save_pair(folder, frame, marks, ruler):
    if not math.isfinite(ruler) or ruler <= 0:
        raise ValueError("尺量间距应为正数，单位 mm")
    length = math.dist(marks["A"]["xyz_mm"], marks["B"]["xyz_mm"])
    if length == 0:
        raise ValueError("请选择两个不同标记")
    target = folder / ("day2_" + timestamp())
    frame.save(target)
    write_json(target / "points.json", marks)
    append_csv(folder / "distances.csv", dict(record=target.name, ruler_mm=ruler,
               camera_mm=length, error_mm=length-ruler, error_pct=100*(length/ruler-1)))
    return length


def save_trial(folder, frame, uv, labels, rows):
    target = folder / ("day3_" + timestamp())
    frame.save(target)
    with (target / "samples.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["stamp_ns", "z_mm", "valid_pixels"])
        writer.writerows(rows)
    result = dict(record=target.name, opening=labels[0], position=labels[1],
                  occlusion=labels[2], u=uv[0], v=uv[1], **statistics(rows))
    write_json(target / "summary.json", result)
    append_csv(folder / "stability.csv", result)
    return result


class Panel:
    def __init__(self, root, camera, folder):
        self.root, self.camera, self.folder = root, camera, folder
        self.live = self.frozen = self.uv = self.trial = None
        self.marks = {}
        self.last_rx = 0
        self.results = {}
        root.title("D435i  |  腕部视觉实验 · 只读")
        root.configure(padx=12, pady=10)
        self.status = tk.StringVar(value="等待彩色图、对齐深度和内参同步…")
        self.message = tk.StringVar(value="在左图点选目标。深度预览中黑色为无效区域。")
        self.readout = tk.StringVar()
        self.mode = tk.StringVar(value="实时")
        self.depth_view = tk.BooleanVar()
        ttk.Label(root, textvariable=self.status).grid(row=0, column=0, columnspan=2, sticky="w")
        left = ttk.Frame(root)
        left.grid(row=1, column=0, sticky="n", pady=8)
        self.view = tk.Canvas(left, width=640, height=480, background="#14212d",
                              highlightthickness=0, cursor="crosshair")
        self.view.pack()
        self.view.bind("<Button-1>", self.click)
        ttk.Label(left, textvariable=self.readout).pack(anchor="w", pady=4)
        ttk.Label(left, textvariable=self.message, wraplength=620, foreground="#135d68").pack(anchor="w")
        right = ttk.Frame(root, padding=(15, 0, 0, 0))
        right.grid(row=1, column=1, sticky="nw", pady=8)

        def group(title):
            box = ttk.LabelFrame(right, text=title, padding=8)
            box.pack(fill="x", pady=(0, 8))
            return box

        one = group("01   检查同步图像")
        ttk.Checkbutton(one, text="显示深度", variable=self.depth_view).pack(side="left")
        ttk.Button(one, text="保存当前帧和内参", command=self.snap).pack(side="right")
        two = group("02   同帧测距 · 先选类型，再点图")
        line = ttk.Frame(two)
        line.pack()
        for name in ("实时", "平面", "方块", "A", "B"):
            ttk.Radiobutton(line, text=name, variable=self.mode, value=name,
                            command=self.change_mode).pack(side="left", padx=3)
        self.points = tk.StringVar(value="尚未定格")
        ttk.Label(two, textvariable=self.points, width=36).pack(anchor="w", pady=4)
        line = ttk.Frame(two)
        line.pack(fill="x")
        ttk.Label(line, text="尺量 mm").pack(side="left")
        self.ruler = ttk.Entry(line, width=8)
        self.ruler.pack(side="left", padx=4)
        ttk.Button(line, text="保存对照", command=self.compare).pack(side="right")
        three = group("03   静止 60 帧 · 每组重新点选")
        self.choices = []
        for name, values in [("夹爪开度", ("小", "中", "大")), ("目标位置", ("远", "中", "近")),
                             ("指尖遮挡", ("无遮挡", "部分遮挡", "完全遮挡"))]:
            line = ttk.Frame(three)
            line.pack(fill="x", pady=2)
            ttk.Label(line, text=name).pack(side="left")
            choice = ttk.Combobox(line, values=values, state="readonly", width=13)
            choice.pack(side="right")
            self.choices.append(choice)
        ttk.Button(three, text="开始记录 60 帧", command=self.start).pack(fill="x", pady=4)
        self.table = tk.StringVar()
        ttk.Label(three, textvariable=self.table, justify="left").pack(anchor="w")
        self.update_table()
        ttk.Button(right, text="重置选点 / 停止本组  (R)", command=self.reset).pack(fill="x")
        ttk.Button(right, text="退出面板  (Q)", command=root.destroy).pack(fill="x", pady=4)
        for key in ("r", "R", "q", "Q"):
            root.bind(key, lambda e: self.reset() if e.char.lower() == "r" else root.destroy())
        self.tick()

    def update_table(self):
        lines = ["开度       远          中          近     (有效帧)"]
        for opening in ("小", "中", "大"):
            values = [self.results.get((opening, p), "—") for p in ("远", "中", "近")]
            lines.append(f"  {opening}          " + "          ".join(map(str, values)))
        self.table.set("\n".join(lines))

    def reset(self):
        self.uv = self.frozen = self.trial = None
        self.mode.set("实时")
        self.marks.clear()
        self.points.set("尚未定格")
        self.message.set("已恢复实时画面，已保存的记录保留。")

    def change_mode(self):
        if self.trial:
            self.mode.set("实时")
        elif self.mode.get() == "实时":
            self.reset()

    def current(self):
        if self.frozen is not None:
            return self.frozen
        if time.monotonic()-self.last_rx < 1:
            return self.live
        return None

    def snap(self):
        frame = self.current()
        if frame is not None:
            target = self.folder / ("day1_" + timestamp())
            frame.save(target)
            self.message.set(f"已保存 {target.name}  |  {self.folder}")

    def click(self, event):
        frame = self.current()
        if frame is None or self.trial:
            return
        h, w = frame.depth.shape
        self.uv = (event.x*w//640, event.y*h//480)
        key = self.mode.get()
        if key != "实时":
            try:
                mark = frame.measure(*self.uv)
            except ValueError as exc:
                self.message.set(str(exc))
                return
            self.frozen = frame
            self.marks[key] = mark
            self.points.set("已定格  |  已选 " + "、".join(self.marks))
            self.message.set("继续选择其他类型并点图。A、B 为同一帧的两个标记中心。")

    def compare(self):
        if not {"A", "B"} <= self.marks.keys():
            self.message.set("先分别选择 A 和 B，再在图中点选对应的两个标记。")
            return
        try:
            ruler = float(self.ruler.get())
        except ValueError:
            self.message.set("请输入尺量间距，单位 mm。")
            return
        try:
            length = save_pair(self.folder, self.frozen, self.marks, ruler)
            self.message.set(f"已存档  |  相机 {length:.2f} mm   尺量 {ruler:.2f} mm   偏差 {length-ruler:+.2f} mm")
        except ValueError as exc:
            self.message.set(str(exc))

    def start(self):
        if self.trial:
            return
        labels = [c.get() for c in self.choices]
        if self.frozen or self.mode.get() != "实时" or not self.uv or self.current() is None:
            self.message.set("请切回实时，在新画面点选同一目标，再开始记录。")
        elif not all(labels):
            self.message.set("请选好实际开度、位置和遮挡程度。")
        else:
            self.trial = (labels, [], self.live.info["stamp_ns"])
            self.camera.frames.clear()

    def collect(self, frame):
        labels, rows, start = self.trial
        stamp = frame.info["stamp_ns"]
        if stamp <= (rows[-1][0] if rows else start):
            return
        rows.append((stamp, *sample(frame.depth, *self.uv)))
        self.message.set(f"请保持静止  |  {len(rows)} / {SAMPLES}")
        if len(rows) == SAMPLES:
            result = save_trial(self.folder, frame, self.uv, labels, rows)
            self.results[tuple(labels[:2])] = result["valid"]
            self.update_table()
            self.trial = self.uv = None
            self.message.set(f"{' / '.join(labels)}    有效 {result['valid']}/60    "
                             f"Z 中位数 {number(result['median_z_mm'])} mm    σZ {number(result['std_z_mm'])} mm")
            for c in self.choices:
                c.set("")

    def paint(self, frame):
        m = frame.info
        self.status.set(f"{'定格' if self.frozen else '实时'}   {m['width']} × {m['height']}   "
                        f"{m['color_encoding']} + {m['depth_encoding']}   同步 {m['matched_hz']:.1f} Hz"
                        f"   有效深度 {m['depth_valid_ratio']:.1%}   |   {m['frame_id']}")
        rgb = frame.rgb
        if self.depth_view.get():
            z = frame.depth
            valid = valid_depth(z)
            gray = np.clip(np.where(valid, z, 0)*.255, 0, 255).astype(np.uint8)
            rgb = cv2.applyColorMap(gray, cv2.COLORMAP_TURBO)[:, :, ::-1]
            rgb[~valid] = 0
        self.photo = ImageTk.PhotoImage(Image.fromarray(rgb).resize((640, 480)))
        self.view.delete("all")
        self.view.create_image(0, 0, anchor="nw", image=self.photo)
        self.readout.set("光学系  |  X 向右，Y 向下，Z 向前，单位 mm")
        if self.uv:
            try:
                xyz = frame.measure(*self.uv)["xyz_mm"]
                self.readout.set(f"像素 {self.uv}    XYZ (mm)    " + "    ".join(map(number, xyz)))
            except ValueError as exc:
                self.readout.set(str(exc))
            pts = {key: (p["u"], p["v"]) for key, p in self.marks.items()}
            pts[""] = self.uv
            for name, (u, v) in pts.items():
                x, y = u*640/m["width"], v*480/m["height"]
                self.view.create_oval(x-6, y-6, x+6, y+6, outline="#00ffff", width=2)
                self.view.create_text(x+14, y-12, text=name, fill="#00ffff")

    def tick(self):
        while self.camera.frames:
            self.live = self.camera.frames.popleft()
            self.last_rx = time.monotonic()
            if self.trial:
                self.collect(self.live)
        current = self.current()
        if current is not None:
            self.paint(current)
        else:
            self.status.set(self.camera.error or "等待同步数据，请检查驱动、话题前缀和时间戳…")
            if self.trial:
                self.trial = self.uv = None
                self.message.set("数据中断，本组未保存，请重新点选。")
        self.root.after(60, self.tick)


def run(node, camera, output):
    root = tk.Tk()
    folder = output / ("session_" + timestamp())
    panel = Panel(root, camera, folder)
    stop = threading.Event()

    def spin():
        while not stop.is_set() and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.1)

    thread = threading.Thread(target=spin, daemon=True)
    thread.start()
    print(f"本次记录目录 {panel.folder}", flush=True)
    try:
        root.mainloop()
    finally:
        stop.set()
        thread.join()
