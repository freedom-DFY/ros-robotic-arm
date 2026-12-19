"""同一腕部安装和桌面布置下的圆柱抓放。默认只读取实时画面。"""
import argparse
import json
import signal
import time
from collections import deque

import cv2
import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from arm6_ros2.coordinate_control import CoordinateSession
from d435i_probe import Camera, OUTPUT, timestamp
from pick_geometry import GRASP_HEIGHT_MM, MIN_HEIGHT_MM, View, at_height, pick_points, silhouette

FIT = OUTPUT / 'handeye_20261217_fixed01/initial_15.json'


class Cycle(CoordinateSession):
    def __init__(self):
        super().__init__('/arm6')
        self.camera = Camera(self, '/camera/camera', False)
        self.camera.frames = deque(maxlen=6)
        self.contact = None
        self.bound = None
        self.rest = 'holding'
        self.create_subscription(String, '/arm6/gripper/grasp_status', self.on_grasp, 10)
        self.opening = self.create_client(Trigger, '/arm6/gripper/open')
        self.grasp = self.create_client(Trigger, '/arm6/gripper/grasp')
        self.release = self.create_client(SetBool, '/arm6/manual/gripper/jog')

    def on_grasp(self, msg):
        self.contact = msg.data

    def pose(self):
        return self.model.forward(self.model.decode(self.ticks)[:6])

    def fresh(self):
        super().fresh()
        if self.bound is not None:
            base, minimum = self.bound
            if (self.pose()[:3, 3]*1000-base) @ self.normal < minimum:
                raise RuntimeError('已到高度下限')
        if self.camera.frames:
            stamp = self.camera.frames[-1].info['stamp_ns']
            if self.get_clock().now().nanoseconds-stamp > 800_000_000:
                raise RuntimeError('相机反馈中断')

    def observe(self):
        frames = self.camera.frames
        frames.clear()
        end = time.monotonic()+2
        while len(frames) < 6:
            self.pump(.04)
            if time.monotonic() > end:
                raise RuntimeError('缺少同步的彩色图和深度图')
        self.fresh()
        image = cv2.cvtColor(frames[-1].rgb, cv2.COLOR_RGB2BGR)
        depth = np.median([f.depth for f in frames], axis=0)
        k = np.array(frames[-1].info['k']).reshape(3, 3)
        return View(image, depth, k, self.pose() @ self.camera_in_tool)

    def grip(self, client, timeout):
        self.fresh()
        if self.state != self.rest or not client.service_is_ready():
            raise RuntimeError('夹爪未就绪')
        request = SetBool.Request(data=True) if client is self.release else Trigger.Request()
        reply = self.wait_future(client.call_async(request), 3.)
        if not reply.success:
            raise RuntimeError(reply.message)
        end = time.monotonic()+timeout
        try:
            self.pump(.15)
            while self.state in ('moving', 'calibrating'):
                self.fresh()
                if time.monotonic() > end:
                    raise RuntimeError('夹爪超时')
                self.pump(.05)
        except (KeyboardInterrupt, RuntimeError):
            self.wait_future(self.stop_client.call_async(Trigger.Request()), 3.)
            raise
        if self.state != 'holding':
            raise RuntimeError('夹爪动作中断')
        self.rest = 'holding'

    def move(self, name, position, base, minimum, *, contact=False):
        self.fresh()
        if self.state != self.rest:
            raise RuntimeError('运动已中断')
        goal = np.eye(4)
        goal[:3, :3] = self.rotation
        goal[:3, 3] = position/1000
        joints = self.model.inverse(goal, self.state_vector()[:6])
        plan = self.current_plan(joints)
        xyz = np.array([self.model.forward(plan.sample(t)[:6])[:3, 3]*1000
                        for t in np.linspace(0, plan.duration, 81)])
        if np.min((xyz-base) @ self.normal) <= minimum:
            raise ValueError('轨迹低于高度下限')
        self.bound = base, minimum
        if contact:
            # 最后的贴近动作只执行一次，避免在桌面附近追加修正。
            self.origin = self.pose()
            delta = goal[:3, 3]-self.origin[:3, 3]
            distance = np.linalg.norm(delta)
            if not 0 < distance < .034:
                raise ValueError('最后一段下探距离异常')
            self.direction = delta/distance
            if not self.execute_plan(name, plan, goal, straight=True, allow_residual=True):
                raise RuntimeError('下探未到位')
        else:
            self._run_leg(name, joints, goal)
        self.bound = None
        last = self.record['tests'][-1]
        # 只有轨迹客户端自己结束的目标才能从 stopped 接续。
        if self.state != 'holding' and not (
                self.state == 'stopped' and 'completion_basis' in last
                and last['controller_result']['message'] == 'Action canceled'):
            raise RuntimeError('外部停止')
        self.rest = self.state

    def pick(self, top):
        n, r = self.normal, self.rotation
        self.grip(self.opening, 20.)
        if self.ticks[6] >= 735:
            raise RuntimeError('夹爪未完全打开')
        self.move('pre', top+84*n-r @ [-4., 15., 0.], top-20*n, 75)
        top, height = self.observe().cylinder(top, n, r)
        floor, near, pick, test, high = pick_points(top, height, r, n)
        self.event('target', top_mm=top.tolist(), height_mm=height, grasp_height_mm=GRASP_HEIGHT_MM)
        self.move('near', near, floor, 32)
        x, y, area = silhouette(self.observe().image)
        if not (405 <= x <= 480 and 145 <= y < 245 and area > 20500):
            raise ValueError('圆柱未对齐')
        self.move('pick', pick, floor, MIN_HEIGHT_MM, contact=True)
        x, y, area = silhouette(self.observe().image)
        if not (410 <= x <= 505 and 201 <= y <= 312 and area > 19000):
            raise ValueError('圆柱偏出夹持区')
        self.grip(self.grasp, 52.)
        held = self.ticks[6]
        if self.contact != 'obstructed' or not 1480 <= held <= 1615:
            raise RuntimeError('未检测到预期接触')
        self.event('grasp', tick=held)
        before = silhouette(self.observe().image)
        self.move('proof_lift', test, floor, 9)
        self.check_load(held, before, 21)
        self.move('clear', high, floor, 15)
        self.check_load(held, before, 35)
        return held, before

    def check_load(self, held, before, tolerance):
        view = self.observe()
        x, y, area = silhouette(view.image)
        if (abs(self.ticks[6]-held) >= 10 or abs(before[1]-y) >= tolerance
                or abs(before[0]-x) >= 20 or area <= 20000 or not .8 < area/before[2] < 1.22):
            raise RuntimeError('圆柱相对夹爪移动')
        return view

    def place(self, ring, held, before):
        n, r = self.normal, self.rotation
        self.move('transfer', ring+106*n-r @ [-1., 16., 0.], ring, 67)
        centre = self.check_load(held, before, 35).ring(ring, n)
        place = at_height(centre, n, r @ [6., -18., 0.], 29.)
        self.move('lower', place, centre, 24)
        if abs(self.ticks[6]-held) >= 10:
            raise RuntimeError('夹持开度发生变化')
        for _ in range(7):
            self.grip(self.release, 5.)
        if self.ticks[6] >= held-100:
            raise RuntimeError('未充分松爪')
        self.move('withdraw', place+80*n, centre, 21)
        self.record['completed'] = True
        self.event('end', state=self.state, ticks=self.ticks)
        cv2.imwrite(str(self.output.with_suffix('.png')), self.observe().image)

    def run(self, execute):
        self.read_controller()
        self.speed_scale = .25
        self.capture_initial()
        self.camera_in_tool = np.linalg.inv(self.model.tcp) @ np.array(json.loads(FIT.read_text())['T_E_C_m'])
        view = self.observe()
        self.rotation = self.pose()[:3, :3]
        if view.image.shape[:2] != (480, 640) or self.rotation[2, 2] > -.97:
            raise ValueError('请使用 640×480 的俯视观察位')
        self.normal, top, ring = view.locate(self.rotation)
        self.event('scene', top_mm=top.tolist(), ring_mm=ring.tolist(), grasp_height_mm=GRASP_HEIGHT_MM)
        if execute:
            if self.state != 'holding' or not self.stop_client.service_is_ready():
                raise RuntimeError('请确认点动面板处于使能保持状态')
            self.output = OUTPUT / 'auto_pick' / ('cycle_'+timestamp()+'.json')
            held, contour = self.pick(top)
            self.place(ring, held, contour)


def interrupt(signum, frame):
    raise KeyboardInterrupt('中止本轮抓放')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute', action='store_true', help='实机执行一次抓取和放置')
    args = parser.parse_args()
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, interrupt)
    node = Cycle()
    try:
        node.run(args.execute)
    except BaseException as exc:
        node.cancel_own_motion()
        node.event('abort', reason=str(exc), state=node.state, ticks=node.ticks)
        raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
