"""World-coordinate point planning and a sampled workspace, without ROS I/O."""

from dataclasses import dataclass
import itertools
import math

import numpy as np

from arm6_ros2.config import TCP_SPEED_LIMIT_M_S
from arm6_ros2.model import vector
from arm6_ros2.trajectory import Plan


def point_mm(values, label):
    try:
        return vector([float(value) for value in values], 3, label)/1000.
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f'{label}：X、Y、Z 必须是有限数字，单位 mm') from exc


def point_plan(model, start, target, speed_scale=1.):
    """One joint segment, within joint limits and the sampled TCP speed limit."""
    if not math.isfinite(speed_scale) or not .1 <= speed_scale <= 1.:
        raise ValueError('速度比例必须在 10% 至 100% 之间')
    start = vector(start, 7, 'start')
    target = np.r_[vector(target[:6], 6, 'target joints'), start[6]]
    automatic = Plan(model, start, [target])
    times = np.linspace(0., automatic.duration, 1001)
    xyz = np.array([model.forward(automatic.sample(t)[:6])[:3, 3] for t in times])
    peak = float(np.linalg.norm(np.diff(xyz, axis=0), axis=1).max()/(times[1]-times[0]))
    duration = max(automatic.duration*1.001, automatic.duration*peak/TCP_SPEED_LIMIT_M_S*1.01)/speed_scale
    return Plan(model, start, [target], [duration])


@dataclass
class PointRoute:
    start: np.ndarray
    positions: tuple
    joints: tuple
    poses: tuple
    plans: tuple
    keep_orientation: bool
    speed_scale: float


def plan_points(model, start, points_mm, *, keep_orientation=False, speed_scale=1., checkpoint=lambda: None):
    """Preflight both absolute world targets before any motion is requested."""
    if len(points_mm) != 2:
        raise ValueError('请填写 A、B 两个世界坐标点')
    positions = tuple(point_mm(values, label) for values, label in zip(points_mm, ('A', 'B')))
    start = vector(start, 7, 'start').copy()
    model.encode(start)
    initial_pose = model.forward(start[:6])
    seed = start[:6].copy()
    joints, poses, plans = [], [], []
    previous = start
    for label, position in zip(('A', 'B'), positions):
        checkpoint()
        try:
            if keep_orientation:
                pose = initial_pose.copy()
                pose[:3, 3] = position
                q = model.inverse(pose, seed)
            else:
                q = model.inverse_position(position, seed)
                pose = model.forward(q)
            target = np.r_[q, start[6]]
            plans.append(point_plan(model, previous, target, speed_scale))
        except ValueError as exc:
            raise ValueError(f'{label} 点预检失败：{exc}') from exc
        joints.append(q)
        poses.append(pose)
        previous, seed = target, q
    checkpoint()
    return PointRoute(start, positions, tuple(joints), tuple(poses), tuple(plans),
                      bool(keep_orientation), speed_scale)


def sampled_workspace(model, samples=8192):
    """Deterministic joint-limit samples; bounds are estimates, not reachability guarantees."""
    if samples < 1:
        raise ValueError('Workspace sample count must be positive')
    indices = np.arange(1, samples+1)
    columns = []
    for base in (2, 3, 5, 7, 11, 13):
        remaining = indices.copy()
        fraction = np.zeros(samples)
        weight = 1.
        while np.any(remaining):
            weight /= base
            fraction += (remaining % base)*weight
            remaining //= base
        columns.append(fraction)
    unit = np.column_stack(columns)
    corners = np.array(list(itertools.product((0., 1.), repeat=6)))
    unit = np.vstack([unit, corners, np.full((1, 6), .5)])
    q = model.lower+unit*(model.upper-model.lower)
    transforms = np.broadcast_to(np.eye(4), (len(q), 4, 4)).copy()
    for index, (a, d, alpha, offset) in enumerate(zip(model.a_prev, model.d, model.alpha_prev, model.offset)):
        theta = q[:, index]+offset
        c, s = np.cos(theta), np.sin(theta)
        ca, sa = math.cos(alpha), math.sin(alpha)
        local = np.zeros((len(q), 4, 4))
        local[:, 0, 0], local[:, 0, 1], local[:, 0, 3] = c, -s, a
        local[:, 1, 0], local[:, 1, 1], local[:, 1, 2], local[:, 1, 3] = s*ca, c*ca, -sa, -d*sa
        local[:, 2, 0], local[:, 2, 1], local[:, 2, 2], local[:, 2, 3] = s*sa, c*sa, ca, d*ca
        local[:, 3, 3] = 1.
        transforms = transforms @ local
    xyz = (transforms @ model.tcp)[:, :3, 3]*1000.
    return {'minimum_mm': xyz.min(axis=0).tolist(), 'maximum_mm': xyz.max(axis=0).tolist(),
            'samples': len(q), 'kind': 'joint-limit model samples; not a guaranteed reachable box'}
