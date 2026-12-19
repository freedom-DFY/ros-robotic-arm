"""步骤 07 离线检查。读取已配对的静态图像，不连接 ROS、串口或运动服务。"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from arm6_ros2.config import load_parameters
from arm6_ros2.model import ArmModel
from arm6_ros2.point_sequence import plan_points
from check_pose_pairs import review
from d435i_probe import point, sample
from solve_handeye import rigid

CONFIG = Path(__file__).resolve().parents[1] / "arm6_ros2/config/arm6_calibration.yaml"


def observe(depth, info, base_camera, uv):
    u, v = uv
    z = [sample(frame, round(u), round(v))[0] for frame in depth]
    z = [d for d in z if d is not None]
    if len(z) != len(depth):
        raise ValueError(f"{uv} 仅 {len(z)} 帧有效，请复查深度")
    xyz = point(u, v, float(np.median(z)), info)
    base = base_camera[:3, :3] @ xyz + base_camera[:3, 3]*1000
    return dict(uv_px=list(uv), valid=len(z), depth_std_mm=float(np.std(z)),
                camera_mm=xyz, base_mm=base.tolist())


def inspect_route(model, start, target_mm):
    # 两个独立的模型检查。关节插值不保证 TCP 直线，直线逆解也不保证时间可行。
    initial = model.forward(start[:6])
    goal = initial.copy()
    goal[:3, 3] = np.array(target_mm) / 1000
    result = {}
    try:
        line = model.cartesian_path(start[:6], goal)
        back = model.cartesian_path(line[-1], initial)
        qs = np.vstack([start[:6], line, back])
        for q in qs:
            model.encode(np.r_[q, start[6]])
        result["linear_ik"] = dict(segments=[len(line), len(back)],
            max_step_deg=float(np.degrees(np.abs(np.diff(qs, axis=0))).max()),
            joint_span_deg=np.degrees(np.ptp(qs, axis=0)).tolist(),
            return_joint_delta_deg=np.degrees(qs[-1]-qs[0]).tolist())
    except ValueError as exc:
        result["linear_ik"] = dict(error=str(exc))
    try:
        route = plan_points(model, start, [target_mm, initial[:3, 3]*1000],
                            keep_orientation=True, speed_scale=.25)
        segments = []
        for plan in route.plans:
            ts = np.linspace(0, plan.duration, max(1001, int(np.ceil(plan.duration*30))+1))
            states = np.array([plan.sample(t) for t in ts])
            transforms = np.stack([model.forward(s[:6]) for s in states])
            xyz = transforms[:, :3, 3]*1000
            axis = xyz[-1] - xyz[0]
            frac = np.clip((xyz-xyz[0]) @ axis / max(axis@axis, 1e-12), 0, 1)
            lateral = np.linalg.norm(xyz - xyz[0] - frac[:, None]*axis, axis=1)
            segments.append(dict(seconds=plan.duration, samples=len(ts),
                joint_change_deg=np.degrees(states[-1, :6]-states[0, :6]).tolist(),
                peak_tcp_mm_s=float(np.max(np.linalg.norm(np.diff(xyz, axis=0),axis=1)/np.diff(ts))),
                deviation_from_segment_mm=float(lateral.max()),
                j5_crosses_zero=bool(states[:,4].min() <= 0 <= states[:,4].max())))
        result["joint_interpolation"] = segments
    except ValueError as exc:
        result["joint_interpolation"] = dict(error=str(exc))
    return result


def check(folder, fit_path, pixels, offset, distance):
    model = ArmModel(load_parameters(CONFIG))
    report = review(folder, model)
    if (max(report["arm_range_rad"]) > .0062 or report["gap_range_mm"] > .25
            or abs(report["first"]["dt_ms"]) > 20 or report["max_abs_dt_ms"] > 40
            or report["unique_pose_stamps"] < 45 or report["max_fk_matrix_element_error"] > 1e-6):
        raise ValueError("静止性、反馈同步或正运动学检查失败")
    ticks = np.array(json.loads((folder / "ticks.json").read_text()))[:, 1:]
    for row in ticks:
        model.encode(model.decode(row))
    fit_bytes = fit_path.read_bytes()
    x = rigid(json.loads(fit_bytes)["T_E_C_m"])
    info = json.loads((folder / "camera_info.json").read_text())
    matches = json.loads((folder / "pose_matches.json").read_text())
    state = np.array(matches[0]["joints"]["positions"])
    model.encode(state)
    bc = rigid(report["first"]["T_B_E_m"]) @ x
    if offset is None:
        board = json.loads((folder / "board_pair.json").read_text())
        if board["image_ns"] != report["first"]["image_ns"] or board["rms_px"] > 1:
            raise ValueError("棋盘与首帧不匹配或重投影偏差过大")
        bp = bc @ rigid(board["T_C_P_m"])
        offset = bp[:3, 2]
        if offset @ (bc[:3, 3] - bp[:3, 3]) < 0:
            offset = -offset
    offset = np.array(offset, dtype=float)
    if not np.isfinite(offset).all() or np.linalg.norm(offset) < 1e-9 or not 0 < distance < np.inf:
        raise ValueError("需要有效的悬停方向和正距离")
    offset = offset / np.linalg.norm(offset) * distance
    with np.load(folder / "depth60.npz") as data:
        depth = data["z"]
    results = []
    for uv in pixels:
        obs = observe(depth, info, bc, uv)
        dest = np.array(obs["base_mm"]) + offset
        obs["hover_mm"] = dest.tolist()
        obs["checks"] = inspect_route(model, state, dest)
        results.append(obs)
    return dict(status="offline_only", collision_checked=False, physical_tcp_checked=False,
        frame=model.p["base_frame"], source=folder.name, image_ns=info["stamp_ns"],
        extrinsics_sha256=hashlib.sha256(fit_bytes).hexdigest(),
        start_tcp_mm=(model.forward(state[:6])[:3,3]*1000).tolist(),
        min_lower_margin_ticks=(ticks[:,:6].min(axis=0)-model.tick_min).tolist(),
        min_upper_margin_ticks=(model.tick_max-ticks[:,:6].max(axis=0)).tolist(),
        offset_B_mm=offset.tolist(), targets=results)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("fit", type=Path)
    parser.add_argument("--pixel", action="append", type=float, nargs=2, required=True)
    parser.add_argument("--direction", type=float, nargs=3, help="基座方向，默认从棋盘指向相机的板面法线")
    parser.add_argument("--distance-mm", type=float, required=True)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    result = check(args.folder, args.fit, args.pixel, args.direction, args.distance_mm)
    text = json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False)
    if args.output:
        with args.output.open("x", encoding="utf-8") as handle:
            handle.write(text + "\n")
    else:
        print(text)
