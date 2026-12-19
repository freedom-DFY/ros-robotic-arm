"""Offline eye-in-hand fit and independent fixed-board check. No ROS access."""
import argparse
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial.transform import Rotation


def rigid(value):
    t = np.asarray(value, dtype=float)
    if (t.shape != (4, 4) or not np.isfinite(t).all()
            or not np.allclose(t[3], [0, 0, 0, 1])
            or not np.allclose(t[:3, :3].T @ t[:3, :3], np.eye(3), atol=1e-6)
            or np.linalg.det(t[:3, :3]) < 0):
        raise ValueError("Invalid rigid transform")
    return t


def read_group(folder):
    rows = []
    for path in folder.glob("*.json"):
        data = path.read_bytes()
        row = json.loads(data)
        if (row["pitch_m"] != 0.015 or row["camera_frame"] != "camera_color_optical_frame"
                or row["tcp"]["frame"] != "arm6_calibrated"):
            raise ValueError(f"Incompatible frame or pitch in {path}")
        row["sha256"] = hashlib.sha256(data).hexdigest()
        rows.append(row)
    rows.sort(key=lambda r: r["image_ns"])
    if not rows:
        raise ValueError(f"No samples in {folder}")
    for key in ("image_ns", "robot_ns", "source"):
        if len({r[key] for r in rows}) != len(rows):
            raise ValueError(f"Duplicate {key}")
    a = np.stack([rigid(r["T_B_E_m"]) for r in rows])
    b = np.stack([rigid(r["T_C_P_m"]) for r in rows])
    return rows, a, b


def solve(a, b, method=cv2.CALIB_HAND_EYE_PARK):
    # OpenCV expects gripper-to-base and target-to-camera, translations in metres.
    args = []
    for poses in (a, b):
        args.extend(([t[:3, :3].copy() for t in poses],
                     [t[:3, 3:4].copy() for t in poses]))
    r, t = cv2.calibrateHandEye(*args, method=method)
    x = np.eye(4)
    x[:3, :3], x[:3, 3] = r, t.ravel()
    return rigid(x)


def center(poses):
    y = np.eye(4)
    y[:3, :3] = Rotation.from_matrix(poses[:, :3, :3]).mean().as_matrix()
    y[:3, 3] = poses[:, :3, 3].mean(axis=0)
    return y


def residual(poses, ref):
    delta = 1000 * (poses[:, :3, 3] - ref[:3, 3])
    angles = Rotation.from_matrix(ref[:3, :3].T @ poses[:, :3, :3]).magnitude()
    return delta, np.linalg.norm(delta, axis=1), np.degrees(angles)


def score(rows, poses, ref):
    delta, dist, angles = residual(poses, ref)
    result = dict(n=len(rows), mean_mm=dist.mean(), max_mm=dist.max(),
                  worst_index=int(dist.argmax()) + 1, mean_deg=angles.mean(),
                  max_deg=angles.max(), mean_xyz_mm=delta.mean(axis=0).tolist(),
                  rms_xyz_mm=np.sqrt((delta**2).mean(axis=0)).tolist(), samples=[])
    for i, row in enumerate(rows):
        info = {k: row[k] for k in ("image_ns", "robot_ns", "source", "sha256",
                                    "dt_ms", "rms_px", "corners")}
        info.update(index=i+1, xyz_B_mm=(poses[i, :3, 3]*1000).tolist(),
                    delta_B_mm=delta[i].tolist(), distance_mm=dist[i], angle_deg=angles[i])
        result["samples"].append(info)
    return result


def fit(rows, a, b):
    if not 15 <= len(rows) <= 25:
        raise ValueError("Expected 15–25 reviewed calibration poses")
    rotations = a[:, :3, :3]
    s = np.linalg.svd((rotations - rotations.mean(axis=0)).reshape(-1, 3),
                      compute_uv=False)
    if s[-1] < 1e-6:
        raise ValueError("Insufficient independent rotation axes")
    x = solve(a, b)
    poses = a @ x @ b
    y = center(poses)
    stats = score(rows, poses, y)
    for i, item in enumerate(stats["samples"]):
        keep = np.arange(len(rows)) != i
        xi = solve(a[keep], b[keep])
        yi = center(a[keep] @ xi @ b[keep])
        _, d, angle = residual(a[i:i+1] @ xi @ b[i:i+1], yi)
        _, dx, dr = residual(xi[None], x)
        item.update(loo_error_mm=d[0], loo_error_deg=angle[0],
                    loo_extrinsic_shift_mm=dx[0], loo_extrinsic_shift_deg=dr[0])
    comparison = {}
    for name in ("TSAI", "HORAUD", "DANIILIDIS", "ANDREFF"):
        try:
            other = solve(a, b, getattr(cv2, "CALIB_HAND_EYE_" + name))
            p = a @ other @ b
            _, d, angles = residual(p, center(p))
            comparison[name] = dict(T_E_C_m=other.tolist(), mean_mm=d.mean(),
                                    max_mm=d.max(), mean_deg=angles.mean())
        except (cv2.error, ValueError) as error:
            comparison[name] = {"error": str(error)}
    return dict(status="offline_candidate", method="PARK", opencv=cv2.__version__,
                convention="T_B_P = T_B_E @ T_E_C @ T_C_P; E = MDH6, C = color optical",
                pitch_m=0.015, T_E_C_m=x.tolist(), T_B_P_reference_m=y.tolist(),
                centered_rotation_singular_values=s.tolist(), fit=stats,
                comparison=comparison)


def validate(rows, a, b, frozen, reference=None):
    x = rigid(frozen["T_E_C_m"])
    fit_rows = frozen["fit"]["samples"]
    if reference is None:
        y = rigid(frozen["T_B_P_reference_m"])
        ref_rows = []
    else:
        ref_rows, ref_a, ref_b = reference
        if len(ref_rows) != 1 or len(rows) > 5:
            raise ValueError("Expected one new reference and up to five validation poses")
        y = ref_a[0] @ x @ ref_b[0]
    for key in ("image_ns", "robot_ns", "source"):
        if {r[key] for r in rows + ref_rows} & {r[key] for r in fit_rows}:
            raise ValueError(f"New data overlaps fit by {key}")
        if ref_rows and ref_rows[0][key] in {r[key] for r in rows}:
            raise ValueError(f"Validation overlaps reference by {key}")
    stats = score(rows, a @ x @ b, y)
    stats["T_B_P_reference_m"] = y.tolist()
    if ref_rows:
        stats["new_reference"] = {k: ref_rows[0][k] for k in ("source", "image_ns", "sha256")}
    return stats


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    parser.add_argument("--validate", type=Path, help="Frozen fit JSON. A reference/ folder denotes a new board position.")
    parser.add_argument("--output", type=Path, help="Write to a new file only")
    args = parser.parse_args()
    ref_dir = args.session / "reference"
    if ref_dir.is_dir() and (not args.validate or any((args.session / "fit").glob("*.json"))):
        parser.error("Use a separate new-board session with --validate and no fit samples")
    if args.validate:
        data = args.validate.read_bytes()
        reference = read_group(ref_dir) if ref_dir.is_dir() else None
        stats = validate(*read_group(args.session / "validation"), json.loads(data), reference)
        result = dict(fit_sha256=hashlib.sha256(data).hexdigest(), validation=stats)
    else:
        result = fit(*read_group(args.session / "fit"))
        stats = result["fit"]
    output = json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False)
    if args.output:
        with args.output.open("x", encoding="utf-8") as handle:
            handle.write(output + "\n")
        print(args.output, stats["n"], "poses, mean/max mm", stats["mean_mm"], stats["max_mm"])
    else:
        print(output)


if __name__ == "__main__":
    main()
