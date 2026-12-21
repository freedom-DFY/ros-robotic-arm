"""在静止采集组里定位直立的红色圆柱。只输出观测，不调用机械臂服务。"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from check_pose_pairs import review
from d435i_probe import OUTPUT, Camera, burst, write_json
from hover_preflight import CONFIG, ArmModel, load_parameters


def detect(path):
    image = cv2.imread(str(path))
    hue, sat, val = cv2.split(cv2.cvtColor(image, cv2.COLOR_BGR2HSV))
    red = ((hue < 12) | (hue >= 170)) & (sat > 95) & (val > 65)
    edges = cv2.findContours(red.astype('uint8'), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]
    large = [p for p in edges if cv2.contourArea(p) > 800]
    if not large:
        raise ValueError('no_red')
    # 蓝垫印花也有红色，先排除凹陷或狭长的色块，再判断候选数量。
    rounded = []
    for p in large:
        area = cv2.contourArea(p)
        if (area / cv2.contourArea(cv2.convexHull(p)) >= .91
                and 4*np.pi*area / cv2.arcLength(p, True)**2 >= .65):
            rounded.append(p)
    if len(rounded) > 1:
        raise ValueError('multiple_red')
    if not rounded:
        raise ValueError('occluded')
    p = rounded[0]
    x, y, w, h = cv2.boundingRect(p)
    if min(x, y, red.shape[1]-x-w, red.shape[0]-y-h) <= 2:
        raise ValueError('clipped')
    center, axes, _ = cv2.fitEllipse(p)
    return np.array(center), np.array(axes), red


def capture(output):
    import rclpy
    from std_msgs.msg import String
    rclpy.init(args=[])
    node = rclpy.create_node('red_cylinder_observer')
    states = set()
    node.create_subscription(String, '/arm6/motion_status', lambda m: states.add(m.data), 10)
    try:
        folder = burst(node, Camera(node, '/camera/camera', False), output)
        write_json(folder/'arm_states.json', sorted(states))
        return folder
    finally:
        node.destroy_node()
        rclpy.shutdown()


def stationary_pose(folder, model, *, save=True):
    if (folder/'arm_states.json').exists():
        states = set(json.loads((folder/'arm_states.json').read_text()))
        if not states or not states <= {'holding', 'stopped'}:
            raise ValueError('arm_not_stationary')
    sync = review(folder, model, save=save)
    if (max(sync['arm_range_rad']) > .0062 or sync['gap_range_mm'] > .25
            or sync['max_abs_dt_ms'] > 40 or sync['unique_pose_stamps'] < 45
            or sync['max_fk_matrix_element_error'] > 1e-6):
        raise ValueError('pose_unstable')
    return np.array(sync['first']['T_B_E_m'])


def locate(folder, extrinsic):
    report = dict(source=folder.name)
    try:
        center, axes, mask = detect(folder/'color.png')
        end, _, _ = detect(folder/'last/color.png')
        report.update(uv_px=center.tolist(), drift_px=float(np.linalg.norm(end-center)))
        if report['drift_px'] > 2:
            raise ValueError('target_moved')
        model = ArmModel(load_parameters(CONFIG))
        flange = stationary_pose(folder, model)
        with np.load(folder/'depth60.npz') as data:
            frames = data['z']
        u, v = np.rint(center).astype(int)
        depths = np.median(frames[:, v-2:v+3, u-2:u+3], axis=(1, 2))
        good = depths > 0
        report['depth_frames'] = int(good.sum())
        if good.sum() < 48 or np.std(depths[good]) > 2 or np.max(depths[good]) >= 65535:
            raise ValueError('depth_unavailable')
        depth = float(np.median(depths[good]))
        k = np.array(json.loads((folder/'camera_info.json').read_text())['k']).reshape(3, 3)
        transform = flange @ extrinsic
        rays = np.linalg.inv(k).T @ transform[:3, :3].T
        origin = transform[:3, 3]*1000
        z = np.median(frames, axis=0)
        iy, ix = np.indices(z.shape)
        radius = min(axes)/2
        r = np.hypot(ix-center[0], iy-center[1])/radius
        def cloud(where):
            return np.column_stack((ix[where], iy[where], np.ones(where.sum()))) @ rays * z[where, None]+origin
        face = cloud((r < .55) & mask & (abs(z-depth) < 12))
        surface = cloud((r > 1.35) & (r < 2.8) & ~mask & (abs(z-depth) < 95) & (z > 0))
        if len(face) < 150 or len(surface) < 500:
            raise ValueError('insufficient_points')
        cf = np.median(face, axis=0)
        normal = np.linalg.eigh(np.cov(face.T))[1][:, 0]
        if normal[2] < 0:
            normal = -normal
        # 在顶面外侧寻找与其平行的局部支撑平面。剔除远处墙面和前景夹指。
        distance = (cf-surface) @ normal
        edges = np.arange(-10, 51, 1)
        hist = np.histogram(distance, edges)[0]
        height = edges[np.argmax(np.convolve(hist, [1, 1, 1], 'same'))]+.5
        support = surface[abs(distance-height) < 3]
        if len(support) < max(500, .2*len(surface)):
            raise ValueError('no_support_plane')
        table = np.linalg.eigh(np.cov(support.T))[1][:, 0]
        if table[2] < 0:
            table = -table
        height = float(table @ (cf-np.mean(support, axis=0)))
        diameter = float(min(axes)*depth/k[0, 0])
        report.update(height_mm=height, apparent_short_axis_mm=diameter, depth_mm=depth,
                      normal_z=float(normal[2]), table_normal=table.tolist())
        if (normal[2] < .94 or normal @ table < .98 or not 16 < height < 24
                or not 29 < diameter < 41 or min(axes)/max(axes) < .75):
            raise ValueError('geometry_mismatch')
        point = origin+np.r_[center, 1.] @ rays*depth
        report.update(status='observed', top_estimate_B_mm=point.tolist())
    except ValueError as error:
        report.update(status='unavailable', reason=str(error))
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folders', type=Path, nargs='*')
    parser.add_argument('--live', action='store_true', help='只读采集并定位一次')
    parser.add_argument('--output', type=Path, default=OUTPUT/'auto_pick')
    parser.add_argument('--fit', type=Path, default=OUTPUT/'handeye_20261217_fixed01/initial_15.json')
    args = parser.parse_args()
    transform = np.array(json.loads(args.fit.read_text())['T_E_C_m'])
    if args.live == bool(args.folders):
        parser.error('指定已有采集目录，或单独使用 --live')
    for path in ([capture(args.output)] if args.live else args.folders):
        result = locate(path, transform)
        if args.live:
            write_json(path/'detection.json', result)
        print(json.dumps(result, ensure_ascii=False, allow_nan=False))
