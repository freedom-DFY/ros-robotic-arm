"""Offline comparison flow and corridor boundaries; never connect to hardware."""

import numpy as np
import pytest

from arm6_ros2.config import DEFAULTS
from arm6_ros2.forward_comparison_test import ForwardComparison
from arm6_ros2.forward_line_test import ENDPOINT_TOLERANCE_M, check_line_deviation
from arm6_ros2.model import ArmModel


@pytest.mark.parametrize('lateral', [.0051, .015, .019999])
def test_line_corridor_allows_deviation_above_old_limit(lateral):
    error = check_line_deviation(np.array([.05, lateral, 0.]),
                                 np.zeros(3), np.array([1., 0., 0.]))
    assert error == pytest.approx(lateral)
    assert ENDPOINT_TOLERANCE_M == .005


@pytest.mark.parametrize('point', [[.05, .020001, 0.], [.121, 0., 0.], [-.021, 0., 0.]])
def test_line_corridor_still_rejects_more_than_twenty_mm(point):
    with pytest.raises(RuntimeError, match='20 mm'):
        check_line_deviation(np.array(point), np.zeros(3), np.array([1., 0., 0.]))


class OfflineComparison(ForwardComparison):
    def __init__(self, fail_on=None):
        self.settings = dict(DEFAULTS)
        self.model = ArmModel(self.settings)
        self.ticks = (3448, 1226, 1393, 3157, 1796, 3611, 4114)
        self.current = self.model.decode(self.ticks)
        self.initial = self.current.copy()
        self.state = 'holding'
        self.record = {'events': [], 'tests': [], 'completed': False}
        self.calls = []
        self.fail_on = fail_on

    def read_controller(self):
        pass

    def fresh(self):
        pass

    def pump(self, duration):
        pass

    def event(self, event_type, **values):
        self.record['events'].append(dict(event=event_type, **values))

    def state_vector(self):
        return self.current.copy()

    def execute_plan(self, name, plan, target_pose, *, straight=False, allow_residual=False):
        self.calls.append((name, straight, plan))
        if name == self.fail_on:
            raise RuntimeError('External disable')
        self.current = plan.points[-1].copy()
        self.ticks = self.model.encode(self.current)
        assert np.linalg.norm(self.model.forward(self.current[:6])[:3, 3]-target_pose[:3, 3]) < 1e-5
        return True


def test_comparison_moves_endpoint_returns_to_same_start_then_runs_line():
    test = OfflineComparison()
    test.run_comparison()
    assert [(name, line) for name, line, _ in test.calls] == [
        ('endpoint_100mm_1', False), ('return_to_test_start_1', False), ('straight_100mm', True)]
    assert len(test.calls[0][2].points) == 2  # One start and one endpoint.
    assert np.allclose(test.calls[1][2].points[-1][:6], test.initial[:6])
    assert len(test.calls[2][2].points) > 2
    displacement = np.array(test.record['target_tcp_mm'])-test.record['start_tcp_mm']
    assert np.linalg.norm(displacement) == pytest.approx(100.)
    assert displacement[2] == 0.
    assert all(np.allclose(point[6], test.initial[6]) for _, _, plan in test.calls for point in plan.points)
    assert test.record['completed'] is True


def test_interruption_does_not_start_return_or_second_test():
    test = OfflineComparison(fail_on='endpoint_100mm_1')
    with pytest.raises(RuntimeError, match='External disable'):
        test.run_comparison()
    assert len(test.calls) == 1
    assert test.record['completed'] is False
