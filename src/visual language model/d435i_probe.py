"""只读 ROS 2 相机。相机点在彩色光学系内，机械臂位姿保留原基座坐标系。"""
import argparse
from collections import deque
import csv
from dataclasses import dataclass
from datetime import datetime
import json
import math
from pathlib import Path
import time

import cv2
import numpy as np


TOPICS = ("color/image_raw", "aligned_depth_to_color/image_raw", "color/camera_info")
OUTPUT = Path(__file__).resolve().parents[2] / "camera_runs"
SAMPLES = 60


def timestamp():
    return datetime.now().strftime("%Y%m%d_%H%M%S_%f")


def depth_mm(raw, encoding):
    if encoding == "16UC1" and raw.dtype == np.uint16:
        return raw
    if encoding == "32FC1" and raw.dtype == np.float32:
        return raw * 1000.0
    raise ValueError(f"深度编码与数据类型不支持 {encoding} / {raw.dtype}")


def valid_depth(z):
    ok = np.isfinite(z) & (z > 0)
    if z.dtype == np.uint16:
        ok &= z != 65535  # 量程饱和
    return ok


def sample(depth, u, v):
    h, w = depth.shape
    if not (0 <= u < w and 0 <= v < h):
        raise ValueError("像素超出图像范围")
    patch = depth[max(0, v-2):v+3, max(0, u-2):u+3]
    valid = patch[valid_depth(patch)]
    return (float(np.median(valid)) if valid.size else None), int(valid.size)


def point(u, v, z, info):
    k = np.array(info["k"]).reshape(3, 3)
    d = np.array(info["d"], dtype=float)
    pixel = np.array([[[u, v]]], dtype=float)
    if d.any():
        if info["distortion_model"] not in ("plumb_bob", "rational_polynomial"):
            raise ValueError("未支持此畸变模型，无法反投影")
        x, y = cv2.undistortPoints(pixel, k, d)[0, 0]
    else:
        x, y = (u-k[0, 2])/k[0, 0], (v-k[1, 2])/k[1, 1]
    return [float(x*z), float(y*z), z]


def statistics(rows):
    zs = [z for _, z, _ in rows if z is not None]
    return dict(frames=len(rows), valid=len(zs), valid_ratio=len(zs)/len(rows),
                median_z_mm=float(np.median(zs)) if zs else None,
                std_z_mm=float(np.std(zs)) if len(zs) >= 2 else None)


def write_json(path, data):
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False) + "\n")


def append_csv(path, data):
    with path.open("a", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, fieldnames=data)
        if f.tell() == 0:
            writer.writeheader()
        writer.writerow(data)


@dataclass
class Frame:
    rgb: np.ndarray
    depth: np.ndarray
    info: dict

    def measure(self, u, v):
        z, n = sample(self.depth, u, v)
        if z is None:
            raise ValueError("邻域没有有效深度，请避开边缘、反光或过近区域")
        return dict(u=u, v=v, valid_pixels=n, xyz_mm=point(u, v, z, self.info))

    def save(self, folder):
        folder.mkdir(parents=True, exist_ok=False)
        if not cv2.imwrite(str(folder / "color.png"), cv2.cvtColor(self.rgb, cv2.COLOR_RGB2BGR)):
            raise OSError("彩色图写入失败")
        if self.depth.dtype == np.uint16:
            if not cv2.imwrite(str(folder / "aligned_depth_mm.png"), self.depth):
                raise OSError("深度图写入失败")
        else:
            np.save(folder / "aligned_depth_mm.npy", self.depth)
        write_json(folder / "camera_info.json", self.info)


def stamp_ns(msg):
    s = msg.header.stamp
    return s.sec * 10**9 + s.nanosec


def hz(stamps):
    if len(stamps) < 2 or stamps[-1] <= stamps[0]:
        return 0.0
    return round((len(stamps)-1)*1e9/(stamps[-1]-stamps[0]), 3)


class Camera:
    def __init__(self, node, prefix, best_effort):
        from cv_bridge import CvBridge
        from message_filters import Subscriber, TimeSynchronizer
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, Image

        self.bridge = CvBridge()
        self.frames = deque(maxlen=90)
        self.error = ""
        self.stamps = {}
        self.subs = []
        self.sync_stamps = deque(maxlen=150)
        for suffix, kind in zip(TOPICS, (Image, Image, CameraInfo)):
            topic = prefix.rstrip("/") + "/" + suffix
            sub = Subscriber(node, kind, topic, qos_profile_sensor_data if best_effort else 10)
            self.stamps[topic] = deque(maxlen=150)
            sub.registerCallback(lambda msg, t=topic: self.stamps[t].append(stamp_ns(msg)))
            self.subs.append(sub)
        self.sync = TimeSynchronizer(self.subs, 15)
        self.sync.registerCallback(self.receive)

    def receive(self, color, depth, info):
        try:
            if len({(m.width, m.height, m.header.frame_id) for m in (color, depth, info)}) != 1:
                raise ValueError("三路尺寸或坐标系不一致，请检查深度对齐")
            if not info.header.frame_id or not (info.k[0] > 0 and info.k[4] > 0):
                raise ValueError("光学坐标系或彩色内参无效")
            stamp = stamp_ns(info)
            if self.sync_stamps and stamp == self.sync_stamps[-1]:
                return
            self.sync_stamps.append(stamp)
            rgb = self.bridge.imgmsg_to_cv2(color, "rgb8")
            z = depth_mm(self.bridge.imgmsg_to_cv2(depth), depth.encoding)
            meta = dict(stamp_ns=stamp, frame_id=info.header.frame_id, width=info.width,
                        height=info.height, color_encoding=color.encoding,
                        depth_encoding=depth.encoding, saved_depth_unit="mm",
                        distortion_model=info.distortion_model, d=list(info.d),
                        k=info.k.tolist(), r=info.r.tolist(), p=info.p.tolist(),
                        topic_hz={k: hz(v) for k, v in self.stamps.items()},
                        matched_hz=hz(self.sync_stamps), matched_count=len(self.sync_stamps),
                        depth_valid_ratio=float(np.mean(valid_depth(z))))
            self.frames.append(Frame(rgb, z, meta))
            self.error = ""
        except Exception as exc:
            # Exceptions must not escape the message_filters synchronizer lock.
            self.error = str(exc)


def match_poses(ns, joints, poses):
    """按共同的关节与 TCP 消息时间找最近邻，缺失配对保留为空。"""
    stamps = sorted(joints.keys() & poses.keys())
    matches = []
    for t in map(int, ns):
        stamp = min(stamps, key=lambda s: abs(s-t), default=None)
        row = dict(image_ns=t, robot_ns=stamp)
        if stamp is not None:
            row.update(dt_ms=(stamp-t)/1e6, joints=joints[stamp], tcp=poses[stamp])
        matches.append(row)
    return matches


def burst(node, camera, output):
    """保留首尾图与 60 帧对齐深度，供离线选点。编码器无消息头，另记接收时刻。"""
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Int32MultiArray

    ticks = []
    joints, poses = {}, {}

    def joint_cb(msg):
        joints[stamp_ns(msg)] = dict(names=list(msg.name), positions=list(msg.position))

    def pose_cb(msg):
        p, q = msg.pose.position, msg.pose.orientation
        poses[stamp_ns(msg)] = dict(frame=msg.header.frame_id, xyz_m=[p.x, p.y, p.z],
                                   xyzw=[q.x, q.y, q.z, q.w])

    node.create_subscription(JointState, "/arm6/joint_states", joint_cb, 10)
    node.create_subscription(PoseStamped, "/arm6/tcp_pose", pose_cb, 10)
    node.create_subscription(Int32MultiArray, "/arm6/encoder_ticks",
                             lambda m: ticks.append((time.time_ns(), *m.data)), 10)
    deadline = time.monotonic() + 20
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.1)
        if len(camera.frames) >= SAMPLES + 20:
            # 30 Hz 配置，留三帧时间等待同一时段的机器人反馈。
            frames = list(camera.frames)[-SAMPLES-3:-3]
            gaps = np.diff([f.info["stamp_ns"] for f in frames])
            if np.all((gaps > 0) & (gaps < 50_000_000)):
                break
    else:
        raise SystemExit(camera.error or "未获得连续 60 帧，请检查 30 Hz 相机同步和丢帧情况")
    if len(frames) != SAMPLES:
        raise SystemExit(camera.error or "未收到 60 帧同步数据")
    ns = np.array([f.info["stamp_ns"] for f in frames])
    if np.any(np.diff(ns) <= 0):
        raise SystemExit("时间戳回退，请重新采集")
    target = output / ("wrist_" + timestamp())
    frames[0].save(target)
    frames[-1].save(target / "last")
    write_json(target / "ticks.json", ticks)
    write_json(target / "pose_matches.json", match_poses(ns, joints, poses))
    np.savez_compressed(target / "depth60.npz", z=np.stack([f.depth for f in frames]), ns=ns)
    print(target, f"{hz(ns)} Hz", f"编码器反馈 {len(ticks)} 条")
    return target


def self_test():
    info = dict(k=[600., 0., 320., 0., 600., 240., 0., 0., 1.], d=[0.]*5)
    z = np.full((480, 640), 500, np.uint16)
    z[210, 380:382] = [0, 60000]
    assert sample(depth_mm(z, "16UC1"), 380, 210) == (500., 24)
    np.testing.assert_allclose(point(380, 210, 500., info), [50., -25., 500.])
    assert math.isclose(math.dist(point(320, 240, 500., info),
                                  point(440, 240, 500., info)), 100.)
    arr = np.array([[np.nan, np.inf, 0, -1, .5]], np.float32)
    assert sample(depth_mm(arr, "32FC1"), 0, 0) == (None, 0)
    assert sample(depth_mm(arr, "32FC1"), 4, 0) == (500., 1)
    assert sample(np.array([[65535]], np.uint16), 0, 0) == (None, 0)
    result = statistics([(i, 500+i%2, 25) for i in range(60)])
    assert result["std_z_mm"] == .5 and result["valid"] == 60
    assert statistics([(0, None, 0)])["std_z_mm"] is None
    print("模拟自检通过 | 手册示例 XYZ = (50, -25, 500) mm | 两点间距 100 mm | 60 帧 σZ = 0.5 mm")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--prefix", default="/camera/camera")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--self-test", action="store_true", help="离线模拟，不连接 ROS")
    mode.add_argument("--capture", action="store_true", help="采满 150 组同步消息后保存一组并退出")
    mode.add_argument("--burst", action="store_true", help="保留 60 帧深度、首尾图和可用的编码器反馈")
    parser.add_argument("--best-effort", action="store_true", help="仅用于 BEST_EFFORT 发布端")
    parser.add_argument("--output", type=Path, default=OUTPUT)
    args = parser.parse_args()
    if args.self_test:
        self_test()
        return

    import rclpy
    rclpy.init()
    node = rclpy.create_node("d435i_probe")
    try:
        camera = Camera(node, args.prefix, args.best_effort)
        if args.burst:
            return burst(node, camera, args.output)
        if args.capture:
            deadline = time.monotonic()+25
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.1)
                if camera.frames and camera.frames[-1].info["matched_count"] >= 150:
                    folder = args.output / ("day1_" + timestamp())
                    frame = camera.frames[-1]
                    frame.save(folder)
                    print(folder, json.dumps(frame.info, ensure_ascii=False, indent=2))
                    return
            raise SystemExit(camera.error or f"同步消息不足，检查前缀、时间戳和 QoS。收到 {len(camera.sync_stamps)} 组")
        from probe_panel import run
        run(node, camera, args.output)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
