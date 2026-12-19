"""步骤 04，离线配对。本次棋盘有 8×11 个内角点，板面朝向由人工确认。"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from d435i_probe import write_json


def detect_grid(path, top_left_uv=None, bottom_left_uv=None):
    gray = cv2.imread(str(path), 0)
    flags = cv2.CALIB_CB_LARGER | cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY
    ok, xy, meta = cv2.findChessboardCornersSBWithMeta(gray, (5, 5), flags)
    if bottom_left_uv is not None:
        if top_left_uv is not None or not ok or sorted(meta.shape) != [8, 10]:
            raise ValueError("仅支持已核实的底部 10 行、8 列内角点")
        grid = orient(xy.reshape(*meta.shape, 2))
        if np.linalg.norm(grid[-1, 0] - bottom_left_uv) > 3:
            raise ValueError("左下内角点与人工核对位置不匹配")
        return grid
    if top_left_uv is not None:
        # 仅用于已人工确认上边界、左边界和原点的离线复核。
        if not ok or 8 not in meta.shape or min(meta.shape) < 6 or meta.shape == (8, 8):
            # 左下方遮挡时，最大矩形可能缺列。单独搜索完整的上方方阵。
            ok, xy = cv2.findChessboardCornersSB(gray, (8, 8), flags & ~cv2.CALIB_CB_LARGER)
            if not ok:
                raise ValueError("无法可靠确定顶部 6 行、8 列内角点")
            square = xy.reshape(8, 8, 2)
            for turn in range(4):
                candidate = np.rot90(square, turn)
                if (np.linalg.norm(candidate[0, 0] - top_left_uv) <= 3
                        and candidate[0, -1, 0] > candidate[0, 0, 0]
                        and candidate[-1, 0, 1] > candidate[0, 0, 1]):
                    return candidate[:6]
            raise ValueError("方阵与已核对的左上内角点或方向不符")
        grid = orient(xy.reshape(*meta.shape, 2))
        if np.linalg.norm(grid[0, 0] - top_left_uv) > 3:
            raise ValueError("左上内角点与人工核对位置不匹配")
        return grid[:6]
    if not ok or sorted(meta.shape) != [8, 11]:
        ok, xy = cv2.findChessboardCornersSB(gray, (8, 11), flags & ~cv2.CALIB_CB_LARGER)
        if not ok:
            # 夹指靠近外列时，换尺度重新检测完整阵列，按像素中心映回原图。
            large = cv2.resize(gray, None, fx=2, fy=2, interpolation=cv2.INTER_LINEAR)
            ok, xy = cv2.findChessboardCornersSB(large, (8, 11), 0)
            if ok:
                xy = (xy + 0.5) / 2 - 0.5
        if not ok:
            raise ValueError("需检测到 8×11 内角点阵列，请核对视野")
        return orient(xy.reshape(11, 8, 2))
    grid = xy.reshape(*meta.shape, 2)
    return orient(grid)


def orient(grid):
    if len(grid) == 8:
        grid = grid.transpose(1, 0, 2)
    if grid[0, :, 1].mean() > grid[-1, :, 1].mean():
        grid = grid[::-1]
    if grid[:, 0, 0].mean() > grid[:, -1, 0].mean():
        grid = grid[:, ::-1]
    return grid


def pair(folder, origin_uv, top_left_uv=None, bottom_left_uv=None, *, omit_last_col=False):
    review = json.loads((folder / "pose_review.json").read_text())
    matches = json.loads((folder / "pose_matches.json").read_text())
    info = json.loads((folder / "camera_info.json").read_text())
    robot = review["first"]
    if info["stamp_ns"] != robot["image_ns"] or matches[0]["robot_ns"] != robot["robot_ns"]:
        raise ValueError("位姿与首帧的时间不匹配")
    if (top_left_uv is not None or bottom_left_uv is not None) and origin_uv is None:
        raise ValueError("部分棋盘必须同时核对指定边角和物理原点")
    grid = detect_grid(folder / "color.png", top_left_uv, bottom_left_uv)
    # 完整棋盘有 180° 歧义。只有明确指定的物理原点匹配时才反转两轴。
    inverted = (origin_uv is not None and grid.shape[:2] == (11, 8)
                and np.linalg.norm(grid[::-1, ::-1][4, 3] - origin_uv) <= 3)
    if inverted:
        grid = grid[::-1, ::-1]
    # 底部 10 行的第一行对应完整阵列的第二行，棋盘物理坐标保持不变。
    offset = 1 if bottom_left_uv is not None else 0
    origin = grid[4-offset, 3]
    if origin_uv is not None and np.linalg.norm(origin - origin_uv) > 3:
        raise ValueError("与人工核对的物理角点不匹配")
    # 同一块板从左数第 4 列、从下数第 7 行为原点，X 朝右，Y 朝下。
    start, stop = (1, 10) if top_left_uv is None else (0, 6)
    if omit_last_col and (origin_uv is None or grid.shape[:2] != (11, 8)):
        raise ValueError("剔除末列前须确认完整阵列的物理原点")
    cols = 7 if omit_last_col else 8
    uv = np.ascontiguousarray(grid[start-offset:stop-offset, :cols].reshape(-1, 2), dtype=float)
    y, x = np.mgrid[start:stop, :cols]
    xyz = np.column_stack([x.ravel()-3, y.ravel()-4, np.zeros(x.size)]) * .015
    k, d = np.array(info["k"]).reshape(3, 3), np.array(info["d"])
    ok, rv, tv = cv2.solvePnP(xyz, uv, k, d)
    if not ok:
        raise ValueError("无法求解棋盘姿态")
    c_p = np.eye(4)
    c_p[:3, :3], c_p[:3, 3] = cv2.Rodrigues(rv)[0], tv.ravel()
    residual = cv2.projectPoints(xyz, rv, tv, k, d)[0][:, 0] - uv
    rms = float(np.sqrt(np.mean(np.sum(residual**2, axis=1))))
    if not np.isfinite(rms) or rms > 1 or np.min((xyz @ c_p[:3, :3].T + tv.T)[:, 2]) <= 0:
        raise ValueError("棋盘重投影或正深度检查失败")
    record = dict(**robot, T_C_P_m=c_p.tolist(), origin_uv=origin.tolist(),
                  pitch_m=.015, rms_px=rms, corners=len(uv), uv_px=uv.tolist(),
                  xyz_board_m=xyz.tolist(), joints=matches[0]["joints"], tcp=matches[0]["tcp"],
                  camera_frame=info["frame_id"], image="color.png")
    if inverted:
        record.update(grid_reversed_180=True, detection="full grid, manual origin, both axes reversed")
    if omit_last_col:
        record.update(fit_columns=cols, omitted_physical_column=8)
    if top_left_uv is not None:
        record.update(detection="manually anchored top 6 rows, all 8 columns",
                      top_left_uv=grid[0, 0].tolist())
    if bottom_left_uv is not None:
        record.update(detection="manually anchored bottom 10 rows, fit physical rows 2-10",
                      bottom_left_uv=grid[-1, 0].tolist())
    write_json(folder / "board_pair.json", record)
    return record


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("origin_uv", type=float, nargs=2, metavar=("U","V"))
    parser.add_argument("--top-left-uv", type=float, nargs=2, metavar=("U","V"),
                        help="仅限底部遮挡，须核对左上内角点和物理原点")
    parser.add_argument("--bottom-left-uv", type=float, nargs=2, metavar=("U","V"),
                        help="仅限缺少顶行，须核对左下内角点和物理原点")
    parser.add_argument("--omit-last-col", action="store_true", help="剔除受遮挡的物理第 8 列")
    args = parser.parse_args()
    result = pair(args.folder, args.origin_uv, args.top_left_uv, args.bottom_left_uv,
                  omit_last_col=args.omit_last_col)
    print(result["origin_uv"], result["rms_px"], np.array(result["T_C_P_m"]))
