"""Live endpoint -> return -> position-only straight-line comparison over 100 mm."""

import argparse
import json
import math
from pathlib import Path
import signal
import time

import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.parameter import parameter_value_to_python
from rclpy.parameter_client import AsyncParameterClient
from rclpy.signals import SignalHandlerOptions
from trajectory_msgs.msg import JointTrajectoryPoint

from arm6_ros2.config import DEFAULTS, TCP_SPEED_LIMIT_M_S
from arm6_ros2.forward_line_test import (DISTANCE_M, ENDPOINT_TOLERANCE_M,
                                        LINE_DEVIATION_LIMIT_M, LiveLineTest,
                                        check_line_deviation, line_deviation_m)
from arm6_ros2.model import ArmModel, JOINT_NAMES, rotation_vector
from arm6_ros2.point_sequence import point_plan
from arm6_ros2.trajectory import Plan


class ForwardComparison(LiveLineTest):
    def __init__(self, controller='/arm6', output=None, *, node_name='arm6_forward_comparison_test', **node_options):
        super().__init__(controller, node_name=node_name, **node_options)
        self.output = Path(output) if output else None
        self.record = {'events': [], 'tests': [], 'completed': False,
                       'line_deviation_limit_mm': LINE_DEVIATION_LIMIT_M*1000,
                       'endpoint_tolerance_mm': ENDPOINT_TOLERANCE_M*1000,
                       'measurement_basis': 'Encoder feedback and configured CAD kinematics'}

    def save_result(self):
        if self.output is not None:
            self.output.parent.mkdir(parents=True, exist_ok=True)
            self.output.write_text(json.dumps(self.record, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')

    def event(self, event_type, **values):
        entry = dict(event=event_type, **values)
        self.record['events'].append(entry)
        print(json.dumps(entry, ensure_ascii=False), flush=True)
        self.save_result()

    def fresh(self):
        if self.ticks is None or min(self.tick_time, self.state_time) < time.monotonic()-.75:
            raise RuntimeError('Missing or stale encoder/status feedback')
        if self.state == 'fault':
            raise RuntimeError('Controller fault; no automatic reset or retry')

    def state_vector(self):
        self.fresh()
        return self.model.decode(self.ticks)

    def current_plan(self, target):
        return point_plan(self.model, self.state_vector(), target)

    def line_plan(self, target):
        start = self.state_vector()
        pose = self.model.forward(start[:6])
        distance = float(np.linalg.norm(target[:3, 3]-pose[:3, 3]))
        count = max(1, math.ceil(distance/self.settings['cartesian_resolution_m']))
        if count > self.settings['max_waypoints']:
            raise RuntimeError('Straight path exceeds waypoint limit')
        points = []
        q = start[:6].copy()
        for i in range(1, count+1):
            fraction = i/count
            waypoint = pose[:3, 3]+fraction*(target[:3, 3]-pose[:3, 3])
            try:
                following = self.inverse_position(waypoint, q)
            except ValueError as exc:
                raise RuntimeError(f'Straight path IK failed at {distance*fraction*1000:.2f} mm: {exc}') from exc
            jump = float(np.max(np.abs(following-q)))
            if jump > self.settings['max_ik_joint_step_rad']:
                raise RuntimeError(f'Straight path joint jump at {distance*fraction*1000:.2f} mm: '
                                   f'{math.degrees(jump):.2f} deg exceeds '
                                   f'{math.degrees(self.settings["max_ik_joint_step_rad"]):.2f} deg')
            points.append(following)
            q = following
        targets = [np.r_[q, start[6]] for q in points]
        automatic = Plan(self.model, start, targets)
        intervals = np.maximum(np.diff(automatic.times)*1.2,
                               1.875*(distance/len(points))/TCP_SPEED_LIMIT_M_S)
        plan = Plan(self.model, start, targets, np.cumsum(intervals).tolist())
        # Check the actual quintic command segments, not just their IK endpoints.
        largest = 0.
        for t0, t1 in zip(plan.times[:-1], plan.times[1:]):
            for fraction in (0., .25, .5, .75, 1.):
                p = self.model.forward(plan.sample(t0+fraction*(t1-t0))[:6])[:3, 3]
                largest = max(largest, line_deviation_m(p, self.origin[:3, 3], self.direction))
        if largest > LINE_DEVIATION_LIMIT_M:
            raise RuntimeError(f'Quintic command path fails the {LINE_DEVIATION_LIMIT_M*1000:g} mm line corridor')
        self.event('line_preflight', waypoints=len(points), seconds=round(plan.duration, 2),
              planned_length_mm=round(distance*1000, 3),
              sampled_max_line_error_mm=round(largest*1000, 4),
              orientation='free, as requested')
        return plan

    def inverse_position(self, target, seed):
        return self.model.inverse_position(target, seed)

    def execute_plan(self, name, plan, target_pose, *, straight=False, allow_residual=False):
        self.fresh()
        if self.state not in ('holding', 'stopped'):
            raise RuntimeError('Arm is not stationary before '+name)
        if np.max(np.abs(self.state_vector()-plan.start)) > .002:
            raise RuntimeError('Measured start changed during planning')
        if not self.action.wait_for_server(timeout_sec=5.):
            raise RuntimeError('Trajectory action unavailable')
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(JOINT_NAMES)
        goal_wait = min(300., self.settings['max_trajectory_duration_s'])
        nanoseconds = round(goal_wait*1e9)
        goal.goal_time_tolerance.sec, goal.goal_time_tolerance.nanosec = divmod(nanoseconds, 10**9)
        for when, state in zip(plan.times[1:], plan.points[1:]):
            point = JointTrajectoryPoint()
            point.positions = state[:6].tolist()
            nanoseconds = round(when*1e9)
            point.time_from_start.sec, point.time_from_start.nanosec = divmod(nanoseconds, 10**9)
            goal.trajectory.points.append(point)
        self.goal_handle = self.wait_future(self.action.send_goal_async(goal), 8.)
        if not self.goal_handle.accepted:
            self.goal_handle = None
            raise RuntimeError(name+' rejected by controller')
        result = self.goal_handle.get_result_async()
        started = time.monotonic()
        next_report = 0.
        item = {'name': name, 'planned_seconds': plan.duration, 'start_ticks': self.ticks,
                'target_tcp_mm': (1000*target_pose[:3, 3]).tolist(), 'samples': []}
        self.record['tests'].append(item)
        maximum_line_error = 0.
        maximum_progress = 0.
        last_saved = -1.
        tcp_settled = None
        tcp_completed = False
        reference_ended = False
        self.event('motion_started', name=name, seconds=round(plan.duration, 2))
        while not result.done():
            rclpy.spin_once(self, timeout_sec=.05)
            self.fresh()
            elapsed = time.monotonic()-started
            if elapsed > plan.duration+max(0., goal_wait-5):
                raise RuntimeError(name+' still has endpoint error; stopping with existing hold goals before controller timeout')
            position = self.model.forward(self.state_vector()[:6])[:3, 3]
            along = float(np.dot(position-self.origin[:3, 3], self.direction))
            error = line_deviation_m(position, self.origin[:3, 3], self.direction)
            maximum_line_error = max(maximum_line_error, error)
            maximum_progress = max(maximum_progress, along)
            item.update(max_line_error_mm=maximum_line_error*1000,
                        max_progress_mm=maximum_progress*1000,
                        last_ticks=self.ticks, last_state=self.state)
            if straight:
                check_line_deviation(position, self.origin[:3, 3], self.direction)
            endpoint_error = float(np.linalg.norm(position-target_pose[:3, 3]))
            joint_error = np.max(np.abs(self.state_vector()[:6]-plan.points[-1][:6]))
            acceptable = (endpoint_error <= ENDPOINT_TOLERANCE_M and
                          joint_error <= self.settings['home_arrival_tolerance_rad'])
            if elapsed >= plan.duration and acceptable:
                tcp_settled = tcp_settled or time.monotonic()
                if time.monotonic()-tcp_settled >= .5:
                    tcp_completed = True
                    break
            else:
                tcp_settled = None
            if allow_residual and elapsed >= plan.duration+2.:
                reference_ended = True
                break
            if elapsed-last_saved >= .2:
                item['samples'].append([round(elapsed, 3), *self.ticks,
                                        *np.round(position*1000, 4).tolist()])
                last_saved = elapsed
            if elapsed >= next_report:
                self.event('progress', name=name, elapsed_seconds=round(elapsed),
                      forward_mm=round(along*1000, 2), line_error_mm=round(error*1000, 2),
                      state=self.state)
                next_report = elapsed+15
        if (tcp_completed or reference_ended) and not result.done():
            # End the test on its measured TCP criterion without a torque cycle
            # or the fault handler's substitution of feedback for hold goals.
            self.wait_future(self.goal_handle.cancel_goal_async(), 5.)
            outcome = self.wait_future(result, 5.).result
            item['completion_basis'] = (f'TCP within {ENDPOINT_TOLERANCE_M*1000:g} mm for 0.5 s after full reference trajectory; joint error within existing home tolerance; hold goals retained'
                                        if tcp_completed else 'Full reference completed and final residual measured; hold goals retained')
        else:
            outcome = result.result().result
        self.goal_handle = None
        item['controller_result'] = {'code': outcome.error_code, 'message': outcome.error_string}
        self.pump(.4)
        self.fresh()
        actual = self.model.forward(self.state_vector()[:6])
        error = float(np.linalg.norm(actual[:3, 3]-target_pose[:3, 3]))
        angle = float(np.linalg.norm(rotation_vector(actual[:3, :3] @ target_pose[:3, :3].T)))
        item.update(end_ticks=self.ticks, end_tcp_mm=(actual[:3, 3]*1000).tolist(),
                    endpoint_error_mm=error*1000, orientation_error_deg=math.degrees(angle),
                    actual_seconds=time.monotonic()-started)
        if outcome.error_code != 0 and not (tcp_completed or reference_ended):
            raise RuntimeError(name+': '+outcome.error_string)
        if error > ENDPOINT_TOLERANCE_M:
            if allow_residual:
                item['passed'] = False
                self.event('motion_residual', name=name, endpoint_error_mm=round(error*1000, 3),
                      end_ticks=self.ticks)
                return False
            raise RuntimeError(f'{name} endpoint error exceeds {ENDPOINT_TOLERANCE_M*1000:g} mm')
        item['passed'] = True
        self.event('motion_passed', name=name, endpoint_error_mm=round(error*1000, 3),
              max_line_error_mm=round(maximum_line_error*1000, 3),
              end_ticks=self.ticks)
        return True

    def read_controller(self):
        parameters = AsyncParameterClient(self, self.controller)
        if not parameters.wait_for_services(timeout_sec=6.):
            raise RuntimeError('Controller unavailable')
        response = self.wait_future(parameters.get_parameters(list(DEFAULTS)), 10.)
        if any(value.type == 0 for value in response.values):
            raise RuntimeError('Controller parameters are incomplete')
        self.settings = dict(zip(DEFAULTS, map(parameter_value_to_python, response.values)))
        if self.settings['base_frame'] != DEFAULTS['base_frame']:
            raise RuntimeError('Controller base frame differs from the calibrated configuration')
        for key in ('tcp_xyz_m', 'tcp_rpy_rad'):
            if not np.allclose(self.settings[key], DEFAULTS[key], atol=1e-12, rtol=0):
                raise RuntimeError(f'Online {key} differs from the configured grasp-center TCP')
        if not (self.settings['calibration_confirmed'] and self.settings['geometry_confirmed']):
            raise RuntimeError('Calibration confirmation missing')
        self.model = ArmModel(self.settings)
        self.pump(1.)
        self.fresh()
        if self.state not in ('holding', 'stopped'):
            raise RuntimeError('Enable and hold the arm using the desktop panel before testing')

    def reach_pose(self, name, joints, pose):
        previous = None
        for attempt in range(3):
            self.pump(.25)
            current = self.state_vector()
            error = float(np.linalg.norm(self.model.forward(current[:6])[:3, 3]-pose[:3, 3]))
            if previous is not None and error >= previous*.95:
                raise RuntimeError(name+' residual did not improve; existing hold retained')
            if attempt > 0:
                delta = float(np.max(np.abs(joints-current[:6])))
                if delta > self.settings['home_arrival_tolerance_rad']:
                    raise RuntimeError(name+' correction exceeds the configured home tolerance; hold retained')
            plan = self.current_plan(np.r_[joints, current[6]])
            self.event('bounded_terminal_correction' if attempt else 'reference_plan',
                       name=name, attempt=attempt+1, seconds=round(plan.duration, 2),
                       before_error_mm=round(error*1000, 3))
            if self.execute_plan(name+f'_{attempt+1}', plan, pose, allow_residual=True):
                return
            previous = error
        raise RuntimeError(f'{name} endpoint remains outside {ENDPOINT_TOLERANCE_M*1000:g} mm after bounded corrections')

    def run_comparison(self):
        self.read_controller()
        start = self.state_vector()
        self.origin = self.model.forward(start[:6])
        self.direction = np.r_[self.origin[:2, 3], 0.]
        radial_distance = np.linalg.norm(self.direction)
        if radial_distance < 1e-6:
            raise RuntimeError('TCP is over the base; horizontal forward direction is undefined')
        self.direction /= radial_distance
        target = self.origin.copy()
        target[:3, 3] += DISTANCE_M*self.direction
        endpoint = self.model.inverse(target, start[:6])
        self.record.update(settings=self.settings, initial_ticks=self.ticks,
                           start_tcp_mm=(1000*self.origin[:3, 3]).tolist(),
                           target_tcp_mm=(1000*target[:3, 3]).tolist(),
                           direction=self.direction.tolist(), commanded_distance_mm=DISTANCE_M*1000,
                           straight_orientation_constraint='Position only; orientation free')
        # A failed straight preflight does not block the independent endpoint test.
        try:
            self.line_plan(target)
        except (ValueError, RuntimeError) as exc:
            self.event('line_initial_preflight_rejected', reason=str(exc))
        self.reach_pose('endpoint_100mm', endpoint, target)
        self.record['endpoint_test_passed'] = True
        self.event('endpoint_observation_hold', seconds=3)
        self.pump(3.)
        self.fresh()
        self.reach_pose('return_to_test_start', start[:6], self.origin)
        straight = self.line_plan(target)
        passed = self.execute_plan('straight_100mm', straight, target,
                                   straight=True, allow_residual=True)
        self.record['straight_test_passed'] = passed
        self.record['completed'] = passed
        self.event('comparison_completed', passed=passed, state=self.state)


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--controller', default='/arm6')
    parser.add_argument('--output', type=Path,
                        default=Path('/tmp')/f'arm6_forward_comparison_{time.time_ns()}.json',
                        help='Save encoder feedback and test results to this JSON path')
    options = parser.parse_args(args)

    def interrupt(signum, frame):
        raise KeyboardInterrupt()

    previous_handlers = {sig: signal.signal(sig, interrupt) for sig in (signal.SIGINT, signal.SIGTERM)}
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = None
    code = 0
    try:
        node = ForwardComparison(options.controller, options.output)
        node.run_comparison()
        if not node.record['completed']:
            code = 1
    except (Exception, KeyboardInterrupt) as exc:
        code = 130 if isinstance(exc, KeyboardInterrupt) else 1
        if node is not None:
            try:
                node.event('stopped', reason=str(exc) or 'Interrupted')
            finally:
                node.cancel_own_motion()
        else:
            print(str(exc), flush=True)
    finally:
        try:
            if node is not None:
                node.record['last_state'] = node.state
                node.record['last_ticks'] = node.ticks
                try:
                    node.save_result()
                finally:
                    node.destroy_node()
        finally:
            rclpy.try_shutdown()
            for sig, previous in previous_handlers.items():
                signal.signal(sig, previous)
    if code:
        raise SystemExit(code)
