"""步骤 09。回放或只读采集同一组 RGB-D，比较颜色与 YOLO 实例分割。"""
import argparse
import json
from pathlib import Path
from time import perf_counter

import cv2
import numpy as np

from d435i_probe import OUTPUT, SAMPLES, point, timestamp, valid_depth, write_json
from find_cylinder import capture, stationary_pose
from hover_preflight import CONFIG, ArmModel, load_parameters
from pick_geometry import View
from solve_handeye import rigid
from target_segmentation import YoloSegmenter, segment


def surface_point(frames, info, target):
    """只使用掩膜中心的 5×5 邻域。深度、反投影结果均为毫米。"""
    if frames.shape != (SAMPLES, *target.mask.shape):
        raise ValueError('需要与彩色图对齐的 60 帧深度')
    u, v = target.uv
    patch = frames[:, v-2:v+3, u-2:u+3]
    valid = valid_depth(patch) & (patch < 65535)
    depths = [np.median(z[ok]) for z, ok in zip(patch, valid) if ok.sum() >= 13]
    if len(depths) < 48:
        raise ValueError('中心有效深度不足 48 帧')
    spread = float(np.std(depths))
    if spread > 2:
        raise ValueError('中心深度标准差超过 2 mm')
    camera = point(u, v, float(np.median(depths)), info)
    if not np.isfinite(camera).all():
        raise ValueError('反投影无效')
    return dict(camera_mm=camera, depth_frames=len(depths), depth_std_mm=spread)


def save_mask(output, name, image, target):
    overlay = image.copy()
    overlay[target.mask] = .6 * image[target.mask] + np.array([0, 102, 0])
    cv2.drawMarker(overlay, target.uv, (255, 255, 255), cv2.MARKER_CROSS, 21, 2)
    if not (cv2.imwrite(str(output/f'{name}_mask.png'), target.mask.astype('uint8')*255)
            and cv2.imwrite(str(output/f'{name}_overlay.png'), overlay)):
        raise OSError('保存分割结果失败')


def observe(folder, methods, args, model, extrinsic):
    output = args.output/(folder.name+'_'+timestamp())
    output.mkdir(parents=True)
    report = dict(source=str(folder.resolve()), color=args.color, methods={})
    if 'yolo' in methods:
        report.update(weights=str(args.weights.resolve()), label=args.label, conf=args.conf)
    image = cv2.imread(str(folder/'color.png'))
    last = cv2.imread(str(folder/'last/color.png'))
    if image is None or last is None or image.shape != last.shape:
        raise ValueError('需要同尺寸的首尾彩色图')
    info = json.loads((folder/'camera_info.json').read_text())
    with np.load(folder/'depth60.npz') as data:
        frames = data['z']
    try:
        flange = stationary_pose(folder, model, save=False)
        transform = flange @ extrinsic
    except ValueError as error:
        report['pose_error'] = str(error)
        transform = None
    if args.scene and transform is not None:
        rotation = (flange @ model.tcp)[:3, :3]
        k = np.array(info['k']).reshape(3, 3)
        view = View(image, np.median(frames, axis=0), k, transform)
    for name, yolo in methods.items():
        result = dict(status='unavailable')
        report['methods'][name] = result
        try:
            start = perf_counter()
            target = segment(image, args.color, yolo)
            result.update(first_frame_ms=(perf_counter()-start)*1000, uv_px=target.uv,
                          area_px=int(target.mask.sum()), confidence=target.confidence)
            save_mask(output, name, image, target)
            end = segment(last, args.color, yolo)
            result['drift_px'] = float(np.linalg.norm(np.subtract(end.uv, target.uv)))
            if result['drift_px'] > 2:
                raise ValueError('首尾中心位移超过 2 px')
            result.update(surface_point(frames, info, target))
            if transform is None:
                result['status'] = 'camera_only'
                continue
            base = transform[:3, :3] @ result['camera_mm'] + 1000*transform[:3, 3]
            result.update(status='observed', surface_B_mm=base.tolist())
            if args.scene:
                # 与抓放入口一致。传统模式沿用原始全图红色距离变换。
                _, top, ring = view.locate(rotation, target.mask if yolo else None)
                result.update(top_B_mm=top.tolist(), ring_B_mm=ring.tolist())
        except ValueError as error:
            result.update(status='unavailable', reason=str(error))
    if len(methods) == 2:
        color, yolo = report['methods']['color'], report['methods']['yolo']
        for key in ('surface_B_mm', 'top_B_mm'):
            if key in color and key in yolo:
                report['delta_'+key] = float(np.linalg.norm(np.subtract(color[key], yolo[key])))
    write_json(output/'result.json', report)
    print(output, json.dumps(report, ensure_ascii=False, allow_nan=False))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folders', type=Path, nargs='*')
    parser.add_argument('--live', action='store_true', help='订阅 ROS 并采集一组，不发送运动')
    parser.add_argument('--method', choices=['color', 'yolo', 'both'], default='color')
    parser.add_argument('--color', choices=['red', 'blue'], required=True)
    parser.add_argument('--weights', type=Path, help='本地实例分割 .pt 权重')
    parser.add_argument('--label', default='cylinder', help='实例类别名，方块模型可指定 block')
    parser.add_argument('--conf', type=float, default=.5)
    parser.add_argument('--scene', action='store_true', help='附加步骤 08 红色圆柱和胶带圈定位')
    parser.add_argument('--fit', type=Path, default=OUTPUT/'handeye_20261217_fixed01/initial_15.json')
    parser.add_argument('--output', type=Path, default=OUTPUT/'step09'/'observations')
    args = parser.parse_args()
    if args.live == bool(args.folders):
        parser.error('指定已有采集组，或单独使用 --live')
    if args.scene and (args.color != 'red' or args.label != 'cylinder'):
        parser.error('--scene 只适用红色圆柱和胶带圈')
    methods = {}
    if args.method in ('color', 'both'):
        methods['color'] = None
    if args.method in ('yolo', 'both'):
        if not args.weights:
            parser.error('YOLO 模式需要 --weights')
        methods['yolo'] = YoloSegmenter(args.weights, args.label, args.conf)
    extrinsic = rigid(json.loads(args.fit.read_text())['T_E_C_m'])
    model = ArmModel(load_parameters(CONFIG))
    for folder in ([capture(args.output/'raw')] if args.live else args.folders):
        observe(folder, methods, args, model, extrinsic)


if __name__ == '__main__':
    main()
