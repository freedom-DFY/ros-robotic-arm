"""Absolute coordinates, whole-route preflight and workspace estimates, without I/O."""

from concurrent.futures import Future
import itertools
import threading
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import pytest

from arm6_ros2.coordinate_control import CoordinateSession, GuardedAction, SequenceStopped
from arm6_ros2.model import ArmModel
from arm6_ros2.point_sequence import plan_points, point_mm, sampled_workspace


def route_fixture(keep_orientation=False):
    model = ArmModel()
    start = model.decode([3448, 1244, 1394, 3157, 1796, 3611, 4114])
    p = model.forward(start[:6])[:3, 3]*1000
    points = [p+[10., 0., 0.], p+[15., -5., 0.]]
    return model, plan_points(model, start, points, keep_orientation=keep_orientation)


@pytest.mark.parametrize('values', [['', '1', '2'], ['nan', '0', '0'], ['1', 'inf', '0'], ['1', '2']])
def test_invalid_world_coordinates_are_rejected(values):
    with pytest.raises(ValueError, match='A'):
        point_mm(values, 'A')


@pytest.mark.parametrize('keep_orientation', [False, True])
def test_both_points_are_absolute_mm_and_preflighted_with_gripper_held(keep_orientation):
    model, route = route_fixture(keep_orientation)
    start_pose = model.forward(route.start[:6])
    assert np.allclose(route.positions[0], start_pose[:3, 3]+[.01, 0., 0.])
    for position, joints, plan in zip(route.positions, route.joints, route.plans):
        actual = model.forward(joints)
        assert np.linalg.norm(actual[:3, 3]-position) < 1e-5
        if keep_orientation:
            assert np.allclose(actual[:3, :3], start_pose[:3, :3], atol=1e-4)
        assert all(point[6] == route.start[6] for point in plan.points)
    assert np.allclose(route.plans[1].start[:6], route.joints[0])


def test_unreachable_second_point_rejects_the_whole_preflight():
    model, route = route_fixture()
    with pytest.raises(ValueError, match='B 点预检失败'):
        plan_points(model, route.start, [route.positions[0]*1000, [5000., 5000., 5000.]])


def test_workspace_batch_matches_independent_forward_kinematics():
    model = ArmModel()
    result = sampled_workspace(model, samples=1)
    fractions = np.array([[.5, 1/3, 1/5, 1/7, 1/11, 1/13],
                          *itertools.product((0., 1.), repeat=6), [.5]*6])
    joints = model.lower+fractions*(model.upper-model.lower)
    xyz = np.array([model.forward(q)[:3, 3]*1000 for q in joints])
    assert result['samples'] == 66
    assert np.allclose(result['minimum_mm'], xyz.min(axis=0), atol=1e-9)
    assert np.allclose(result['maximum_mm'], xyz.max(axis=0), atol=1e-9)
    assert 'not a guaranteed reachable box' in result['kind']


def test_late_action_acceptance_is_cancelled_after_stop():
    future = Future()
    action = MagicMock()
    action.send_goal_async.return_value = future
    owner = SimpleNamespace(guard=threading.RLock(), generation=1,
                            stop_requested=threading.Event(), pending_goals=set())
    guarded = GuardedAction(action, owner)
    guarded.send_goal_async(object())
    owner.stop_requested.set()
    owner.generation += 1
    handle = MagicMock(accepted=True)
    future.set_result(handle)
    handle.cancel_goal_async.assert_called_once()
    assert not owner.pending_goals


class OfflineSession(CoordinateSession):
    def __init__(self, stop_at_a=False):
        self.model, route = route_fixture()
        self.settings = self.model.p
        self.current = route.start.copy()
        self.initial = {'state': route.start.copy(), 'pose': self.model.forward(route.start[:6]), 'model_key': 'same'}
        self.preview = {'route': route, 'revision': 4, 'model_key': 'same'}
        self.model_key, self.revision = 'same', 4
        self.state = 'holding'
        self.ticks = self.model.encode(self.current)
        self.stop_requested = threading.Event()
        self.stop_at_a = stop_at_a
        self.calls = []

    def ready(self):
        return True

    def fresh(self):
        if self.stop_requested.is_set():
            raise SequenceStopped('Stopped')

    def state_vector(self):
        self.fresh()
        return self.current.copy()

    def reach_pose(self, label, joints, pose):
        self.calls.append(label)
        self.current[:6] = joints
        if self.stop_at_a:
            self.stop_requested.set()

    def event(self, *args, **values):
        pass


def test_sequence_reaches_a_then_b_and_leaves_arm_at_b():
    session = OfflineSession()
    target_b = session.preview['route'].positions[1].copy()
    session.execute_preview()
    assert session.calls == ['前往 A', '前往 B']
    assert np.linalg.norm(session.model.forward(session.current[:6])[:3, 3]-target_b) < 1e-5
    assert session.record['completed'] is True
    assert session.preview is None


def test_stopping_at_a_never_sends_b():
    session = OfflineSession(stop_at_a=True)
    with pytest.raises(SequenceStopped):
        session.execute_preview()
    assert session.calls == ['前往 A']
    assert session.record['completed'] is False


def test_changed_start_invalidates_execution_before_any_goal_is_sent():
    session = OfflineSession()
    session.current[0] += .003
    with pytest.raises(ValueError, match='离开本次起点'):
        session.execute_preview()
    assert session.calls == []
