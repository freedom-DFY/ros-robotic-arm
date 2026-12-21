"""步骤 04 的离线配对核查。只检查时序和运动学，不解手眼外参。"""
import argparse
import json
from pathlib import Path

import numpy as np

from arm6_ros2.config import load_parameters
from arm6_ros2.model import ArmModel, JOINT_NAMES, pose_matrix
from d435i_probe import write_json


def review(folder, model, *, save=True):
    rows = json.loads((folder / "pose_matches.json").read_text())
    with np.load(folder / "depth60.npz") as data:
        stamps = data["ns"].tolist()
    if [r["image_ns"] for r in rows] != stamps or len(stamps) != 60:
        raise ValueError("图像与位姿记录没有逐帧对应")
    offsets, arm, gaps, errors = [], [], [], []
    for row in rows:
        if row["robot_ns"] is None:
            raise ValueError("缺少带时间戳的关节或 TCP 数据")
        joints, tcp = row["joints"], row["tcp"]
        if joints["names"] != [*JOINT_NAMES, "gripper_joint"] or tcp["frame"] != model.p["base_frame"]:
            raise ValueError("关节顺序或基座坐标系与配置不符")
        q = np.array(joints["positions"], dtype=float)
        if q.shape != (7,) or not np.all(np.isfinite(q)):
            raise ValueError("关节数据无效")
        actual = pose_matrix(tcp["xyz_m"], tcp["xyzw"])
        flange = model.chain(q[:6])[-1]
        errors.append(np.max(np.abs(actual - flange @ model.tcp)))
        offsets.append(abs(row["robot_ns"] - row["image_ns"]) / 1e6)
        arm.append(q[:6])
        gaps.append(q[-1] * 1000)
    summary = dict(frames=len(rows), unique_pose_stamps=len(set(r["robot_ns"] for r in rows)),
                   median_abs_dt_ms=float(np.median(offsets)), max_abs_dt_ms=max(offsets),
                   max_image_gap_ms=float(np.max(np.diff(stamps))/1e6),
                   arm_range_rad=np.ptp(arm, axis=0).tolist(),
                   model_gap_mm=float(np.median(gaps)), gap_range_mm=float(np.ptp(gaps)),
                   max_fk_matrix_element_error=float(max(errors)))
    # 只有首尾彩色图可用于角点复查。保留两者的实际时间差，不擅自替代为零。
    for key, row in (("first", rows[0]), ("last", rows[-1])):
        frame_dir = folder if key == "first" else folder / "last"
        info = json.loads((frame_dir / "camera_info.json").read_text())
        if info["stamp_ns"] != row["image_ns"] or info["frame_id"] != "camera_color_optical_frame":
            raise ValueError("首尾图时间戳或彩色光学系不符")
        q = row["joints"]["positions"][:6]
        summary[key] = dict(image_ns=row["image_ns"], robot_ns=row["robot_ns"],
                            dt_ms=row["dt_ms"], T_B_E_m=model.chain(q)[-1].tolist())
    if save:
        write_json(folder / "pose_review.json", summary)
    return summary


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folders", type=Path, nargs="+")
    parser.add_argument("--config", type=Path, default=Path(__file__).resolve().parents[1]
                        / "arm6_ros2/config/arm6_calibration.yaml")
    args = parser.parse_args()
    model = ArmModel(load_parameters(args.config))
    for folder in args.folders:
        result = review(folder, model)
        print(folder.name, {k: v for k, v in result.items() if k not in ("first", "last")})
