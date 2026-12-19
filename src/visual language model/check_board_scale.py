"""用已知棋盘格距和 RGB 位姿核对深度尺度。只读相机存档，不改标定。"""
import argparse
import csv
import json
from pathlib import Path

import cv2
import numpy as np

from d435i_probe import sample, valid_depth, write_json


def board_pose(gray, k, d, pitch):
    # 棋盘可部分出画。剔除不共面的误匹配和图像边界附近的点。
    flags = cv2.CALIB_CB_LARGER | cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY
    candidates = []
    for shape in [(5, 5), (4, 4), (4, 6), (6, 5)]:
        ok, p, meta = cv2.findChessboardCornersSBWithMeta(gray, shape, flags)
        if not ok:
            continue
        grid = np.mgrid[:meta.shape[1], :meta.shape[0]].T.reshape(-1, 2).astype(np.float32)
        _, mask = cv2.findHomography(grid, p, cv2.RANSAC, 1.5)
        if mask is None:
            continue
        keep = mask.ravel().astype(bool)
        keep &= ((p[:, 0] >= 3) & (p[:, 0] < np.array(gray.shape[::-1])-3)).all(axis=1)
        if keep.sum() < 16:
            continue
        img = p[keep, 0]
        xyz = np.c_[grid[keep]*pitch, np.zeros(len(img), np.float32)]
        ok, r, t = cv2.solvePnP(xyz, img, k, d)
        if not ok:
            continue
        estimate = cv2.projectPoints(xyz, r, t, k, d)[0][:, 0]
        rms = float(np.sqrt(np.mean(np.sum((estimate-img)**2, axis=1))))
        calc = (xyz @ cv2.Rodrigues(r)[0].T + t.T)[:, 2]
        if rms <= 1.0 and np.all(calc > 0):
            candidates.append((img, calc, rms))
    if not candidates:
        raise ValueError("无法可靠拟合棋盘。请使用有足够清晰角点的图像。")
    return max(candidates, key=lambda c: len(c[0]))


def project_raw(raw, profiles):
    kd = np.array(profiles["depth/camera_info"]["k"]).reshape(3, 3)
    kc = np.array(profiles["color/camera_info"]["k"]).reshape(3, 3)
    if any(any(profiles[name+"/camera_info"]["d"])
           for name in ("depth", "color")):
        raise ValueError("原始深度重投影仅支持当前无畸变配置")
    ext = profiles["extrinsics/depth_to_color"]
    v, u = np.where(valid_depth(raw))
    rays = np.column_stack((u, v, np.ones_like(v))) @ np.linalg.inv(kd).T
    points = rays * raw[v, u, None]
    rotation = np.array(ext["rotation"]).reshape(3, 3, order="F")
    points = points @ rotation.T + np.array(ext["translation"])*1000
    proj = points @ kc.T
    return proj[:, :2]/proj[:, 2:], points[:, 2]


def check(folder, pitch):
    if not np.isfinite(pitch) or pitch <= 0:
        raise ValueError("格距必须为正数，单位 mm")
    gray = cv2.imread(str(folder/"color.png"), cv2.IMREAD_GRAYSCALE)
    profiles = folder/"profiles.json"
    if profiles.exists():
        data = json.loads(profiles.read_text())
        info = data["color/camera_info"]
        depth_path = folder/"aligned_depth_to_color.png"
        raw = cv2.imread(str(folder/"depth.png"), cv2.IMREAD_UNCHANGED)
        pixels, raw_z = project_raw(raw, data)
    else:
        info = json.loads((folder/"camera_info.json").read_text())
        depth_path = folder/"aligned_depth_mm.png"
    z = cv2.imread(str(depth_path), cv2.IMREAD_UNCHANGED)
    if gray is None or z is None or z.shape != gray.shape or z.dtype != np.uint16:
        raise ValueError("需要同尺寸的彩色图与 16 位毫米对齐深度图")
    k = np.array(info["k"]).reshape(3, 3)
    img, calc, rms = board_pose(gray, k, np.array(info["d"]), pitch)
    rows, ratios, residuals = [], [], []
    for (u, v), predicted in zip(img, calc):
        aligned, count = sample(z, round(u), round(v))
        projected = None
        if aligned is not None:
            ratios.append(aligned/predicted)
            if profiles.exists():
                near = np.linalg.norm(pixels - [u, v], axis=1) < 2.5
                if near.sum() >= 3:
                    projected = float(np.median(raw_z[near]))
                    residuals.append(abs(projected-aligned))
        rows.append([u, v, predicted, aligned, count, projected])
    if not ratios:
        raise ValueError("棋盘角点均无有效深度")
    summary = dict(pitch_mm=pitch, corners=len(img), valid=len(ratios),
                   rms_px=rms, median_aligned_over_pnp=float(np.median(ratios)))
    if residuals:
        summary.update(raw_matches=len(residuals), median_abs_raw_aligned_mm=float(np.median(residuals)),
                       p95_abs_raw_aligned_mm=float(np.percentile(residuals, 95)))
    with (folder/"board_check.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["u", "v", "pnp_z_mm", "aligned_z_mm", "valid_pixels", "raw_in_color_z_mm"])
        writer.writerows(rows)
    write_json(folder/"board_check.json", summary)
    return summary


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--pitch-mm", type=float, default=15.0, help="格距默认 15.0 mm，按连续 5 格 75 mm 折算")
    args = parser.parse_args()
    print(json.dumps(check(args.folder, args.pitch_mm), indent=2))
