"""Desktop world-coordinate panel: measured start -> A -> B, with no line constraint."""

import argparse
from datetime import datetime
import json
from pathlib import Path
import queue
import subprocess
import threading
import time
import tkinter as tk
from tkinter import ttk
from zoneinfo import ZoneInfo

import numpy as np
import rclpy
from rclpy.parameter import parameter_value_to_python
from rclpy.parameter_client import AsyncParameterClient
from rclpy.signals import SignalHandlerOptions
from std_srvs.srv import Trigger

from arm6_ros2.config import DEFAULTS, TCP_SPEED_LIMIT_M_S
from arm6_ros2.forward_comparison_test import ForwardComparison
from arm6_ros2.model import ArmModel
from arm6_ros2.point_sequence import plan_points, point_plan, sampled_workspace


class SequenceStopped(RuntimeError):
    pass


class GuardedAction:
    """Cancel a late goal acceptance after Stop, including while waiting for a reply."""
    def __init__(self, action, owner):
        self.action, self.owner = action, owner

    def wait_for_server(self, **options):
        return self.action.wait_for_server(**options)

    def send_goal_async(self, goal):
        owner = self.owner
        with owner.guard:
            token = owner.generation
            if owner.stop_requested.is_set():
                raise SequenceStopped('任务已停止')
            future = self.action.send_goal_async(goal)
            owner.pending_goals.add(future)

        def accepted(reply):
            try:
                handle = reply.result()
                with owner.guard:
                    cancelled = owner.stop_requested.is_set() or token != owner.generation
                if handle.accepted and cancelled:
                    handle.cancel_goal_async()
            finally:
                with owner.guard:
                    owner.pending_goals.discard(reply)
        future.add_done_callback(accepted)
        return future


class CoordinateSession(ForwardComparison):
    def __init__(self, controller='/arm6', output=None, **options):
        super().__init__(controller, output, node_name='arm6_coordinate_control', **options)
        self.guard = threading.RLock()
        self.stop_requested = threading.Event()
        self.shutdown_requested = threading.Event()
        self.generation = 0
        self.pending_goals = set()
        self.action = GuardedAction(self.action, self)
        self.stop_client = self.create_client(Trigger, self.controller+'/stop')
        self.home_client = self.create_client(Trigger, self.controller+'/home')
        self.parameter_client = AsyncParameterClient(self, self.controller)
        self.parameter_future = None
        self.parameter_requested = 0.
        self.model = None
        self.settings = {}
        self.model_key = None
        self.workspace = None
        self.initial = None
        self.preview = None
        self.revision = 0
        self.speed_scale = 1.
        self.commands = queue.Queue()
        self.messages = queue.Queue()
        self.busy = False
        self.phase = '连接控制器中'
        self.target = None
        self.view = {}
        self.thread = None
        self.last_view = 0.

    def event(self, event_type, **values):
        super().event(event_type, **values)
        if event_type == 'progress':
            self._publish_view(force=True)
            return
        translations = {'reference_plan': '开始阶段', 'bounded_terminal_correction': '末端到位修正',
                        'motion_started': '运动已接收', 'motion_passed': 'TCP 到位',
                        'motion_residual': '完整轨迹结束，记录到位偏差'}
        label = translations.get(event_type, event_type)
        details = '，'.join(f'{key}={value}' for key, value in values.items()
                           if key in ('name', 'seconds', 'endpoint_error_mm', 'reason'))
        self.messages.put(f'{label}：{details}' if details else label)

    def ready(self):
        return (self.model is not None and self.ticks is not None
                and time.monotonic()-min(self.tick_time, self.state_time) < .5
                and self.state in ('holding', 'stopped'))

    def fresh(self):
        if self.stop_requested.is_set():
            raise SequenceStopped('已停止，后续目标不会执行')
        super().fresh()
        if self.busy and self.state in ('disabled', 'read_only'):
            raise SequenceStopped('机械臂已断扭矩或控制器已重启，任务中止')
        self._publish_view()

    def current_plan(self, target):
        return point_plan(self.model, self.state_vector(), target, self.speed_scale)

    def invalidate(self, revision):
        with self.guard:
            self.revision = revision
            self.preview = None

    def submit(self, command, **values):
        with self.guard:
            if self.busy or self.pending_goals:
                self.messages.put('已有任务在处理，请先停止或等其结束。')
                return False
            self.busy = True
            self.generation += 1
            self.stop_requested.clear()
            self.commands.put((command, values))
            return True

    def request_stop(self):
        with self.guard:
            self.stop_requested.set()
            self.generation += 1
            self.preview = None
        self.messages.put('已请求停止并保持，A/B 后续任务已清除。')
        if self.stop_client.service_is_ready():
            future = self.stop_client.call_async(Trigger.Request())

            def stopped(reply):
                try:
                    result = reply.result()
                    self.messages.put('停止确认：'+result.message)
                except Exception as exc:
                    self.messages.put('停止应答异常：'+str(exc))
            future.add_done_callback(stopped)

    def capture_initial(self):
        if not self.ready():
            raise ValueError('请先在点动面板使能并保持，等待新鲜反馈')
        state = self.state_vector()
        self.initial = {'state': state.copy(), 'pose': self.model.forward(state[:6]),
                        'model_key': self.model_key}
        self.record['initial_world_mm'] = (self.initial['pose'][:3, 3]*1000).tolist()
        self.record['frame'] = self.settings['base_frame']
        self.record['initial_captured_at'] = datetime.now(ZoneInfo('Asia/Shanghai')).isoformat(timespec='seconds')
        self.save_result()
        self.preview = None
        self.messages.put('已记录本次起点；只记录当前位置，没有发送运动。')

    def _validate_initial(self):
        if not self.ready():
            raise ValueError('机械臂必须处于已使能保持状态')
        if self.initial is None:
            self.capture_initial()
        if self.initial['model_key'] != self.model_key:
            raise ValueError('模型已变化，请重新记录本次起点')
        if np.max(np.abs(self.state_vector()[:6]-self.initial['state'][:6])) > .002:
            raise ValueError('当前位置已离开本次起点；请回本次起点，或重新记录起点后再预检')

    def preview_points(self, points, keep_orientation, speed_scale, revision):
        self._validate_initial()
        if not (self.settings['calibration_confirmed'] and self.settings['geometry_confirmed']):
            raise ValueError('在线控制器尚未确认编码及几何标定')
        route = plan_points(self.model, self.state_vector(), points,
                            keep_orientation=keep_orientation, speed_scale=speed_scale,
                            checkpoint=self.fresh)
        self.fresh()
        with self.guard:
            if revision != self.revision:
                raise ValueError('输入已改变，本次预检作废')
            self.preview = {'route': route, 'revision': revision, 'model_key': self.model_key}
        self.messages.put(f'两点预检通过；预计合计 {sum(plan.duration for plan in route.plans):.1f} s。点击执行后才会运动。')

    def _run_leg(self, label, joints, pose):
        self.phase = label
        self.target = pose[:3, 3].copy()
        self.origin = self.model.forward(self.state_vector()[:6])
        delta = pose[:3, 3]-self.origin[:3, 3]
        self.direction = delta/np.linalg.norm(delta) if np.linalg.norm(delta) > 1e-9 else np.array([1., 0., 0.])
        self.reach_pose(label, joints, pose)
        self.fresh()
        error = np.linalg.norm(self.model.forward(self.state_vector()[:6])[:3, 3]-pose[:3, 3])
        if error > .005:
            raise ValueError(f'{label} 未满足 5 mm 到位容差，后续动作已中止')

    def execute_preview(self):
        prepared = self.preview
        if prepared is None or prepared['revision'] != self.revision or prepared['model_key'] != self.model_key:
            raise ValueError('请先对当前输入完成预检')
        self._validate_initial()
        route = prepared['route']
        if np.max(np.abs(self.state_vector()[:6]-route.start[:6])) > .002:
            raise ValueError('预检后起点已改变，请重新预检')
        self.preview = None
        self.speed_scale = route.speed_scale
        self.record = {'events': [], 'tests': [], 'completed': False,
                       'frame': self.settings['base_frame'], 'settings': self.settings,
                       'initial_ticks': list(self.ticks), 'points_world_mm': [p.tolist() for p in np.array(route.positions)*1000],
                       'keep_orientation': route.keep_orientation,
                       'measurement_basis': 'Encoder feedback and configured CAD kinematics'}
        for label, joints, pose in zip(('前往 A', '前往 B'), route.joints, route.poses):
            self.fresh()
            if self.state not in ('holding', 'stopped'):
                raise SequenceStopped('机械臂不是保持状态，后续目标未发送')
            self._run_leg(label, joints, pose)
        self.phase = '已到 B，停止并保持'
        self.target = None
        self.record['completed'] = True
        self.event('sequence_completed', name='起点 → A → B')

    def _refresh_parameters(self):
        now = time.monotonic()
        if self.parameter_future is None and now-self.parameter_requested > 3. and self.parameter_client.services_are_ready():
            self.parameter_future = self.parameter_client.get_parameters(list(DEFAULTS))
            self.parameter_requested = now
        if self.parameter_future is None or not self.parameter_future.done():
            return
        future, self.parameter_future = self.parameter_future, None
        response = future.result()
        if any(value.type == 0 for value in response.values):
            raise ValueError('控制器参数不完整，请使用当前版本控制器')
        settings = dict(zip(DEFAULTS, map(parameter_value_to_python, response.values)))
        key = json.dumps(settings, sort_keys=True)
        if key != self.model_key:
            self.settings = settings
            self.model = ArmModel(settings)
            self.model_key = key
            self.initial = self.preview = None
            self.workspace = sampled_workspace(self.model)
            self.messages.put('在线模型已加载；世界坐标系 '+settings['base_frame']+'，单位 mm。')
        if self.initial is None and self.ready():
            self.capture_initial()
            self.phase = '就绪，请填写 A、B 并预检'

    def _publish_view(self, force=False):
        now = time.monotonic()
        if not force and now-self.last_view < .1:
            return
        self.last_view = now
        current = saved = initial = None
        if self.model is not None and self.ticks is not None:
            current = self.model.forward(self.model.decode(self.ticks)[:6])[:3, 3]*1000
            home = self.user_origin or tuple(self.settings['home_ticks'])
            home_state = self.model.decode(tuple(home)+(self.ticks[6],))
            saved = self.model.forward(home_state[:6])[:3, 3]*1000
        if self.initial is not None:
            initial = self.initial['pose'][:3, 3]*1000
        rows = []
        if self.preview is not None:
            route = self.preview['route']
            previous = route.start[:6]
            for label, point, joints, plan in zip(('起点 → A', 'A → B'), route.positions, route.joints, route.plans):
                rows.append((label, (point*1000).tolist(), plan.duration,
                             float(np.degrees(np.max(np.abs(joints-previous))))))
                previous = joints
        distance = None if current is None or self.target is None else float(np.linalg.norm(current-self.target*1000))
        value = dict(online=now-min(self.tick_time, self.state_time) < .5, state=self.state,
                     frame=self.settings.get('base_frame', '—'), busy=self.busy, ready=self.ready(),
                     phase=self.phase, current=None if current is None else current.tolist(),
                     initial=None if initial is None else initial.tolist(), saved=None if saved is None else saved.tolist(),
                     workspace=self.workspace, rows=rows, preview_valid=self.preview is not None,
                     distance=distance)
        with self.guard:
            self.view = value

    def snapshot(self):
        with self.guard:
            return dict(self.view)

    def worker(self):
        try:
            while not self.shutdown_requested.is_set():
                rclpy.spin_once(self, timeout_sec=.03)
                try:
                    self._refresh_parameters()
                except Exception as exc:
                    self.messages.put('读取模型失败：'+str(exc))
                try:
                    command, values = self.commands.get_nowait()
                except queue.Empty:
                    self._publish_view()
                    continue
                try:
                    if command == 'capture':
                        self.phase = '记录起点'
                        self.capture_initial()
                    elif command == 'preview':
                        self.phase = '预检 A、B 中（不运动）'
                        self.preview_points(**values)
                        self.phase = '预检通过，可以执行'
                    elif command == 'execute':
                        self.execute_preview()
                    elif command == 'return':
                        if self.initial is None or not self.ready():
                            raise ValueError('请先记录本次起点，并使能保持')
                        self.preview = None
                        self.speed_scale = 1.
                        point_plan(self.model, self.state_vector(), self.initial['state'])
                        self._run_leg('回本次起点', self.initial['state'][:6], self.initial['pose'])
                        self.phase, self.target = '已回本次起点', None
                    elif command == 'home':
                        if not self.ready() or not self.home_client.service_is_ready():
                            raise ValueError('回示教原点要求控制器已使能并保持')
                        self.preview = None
                        result = self.wait_future(self.home_client.call_async(Trigger.Request()), 8.)
                        if not result.success:
                            raise ValueError(result.message)
                        self.phase = '已请求回示教原点'
                        self.messages.put(result.message)
                except Exception as exc:
                    self.phase, self.target = '任务已停止：'+str(exc), None
                    self.preview = None
                    self.messages.put(self.phase)
                    self.cancel_own_motion()
                finally:
                    with self.guard:
                        self.busy = False
                    self._publish_view(force=True)
        finally:
            self.cancel_own_motion()
            self.record['last_state'] = self.state
            self.record['last_ticks'] = self.ticks
            self.save_result()

    def start(self):
        self.thread = threading.Thread(target=self.worker, daemon=False)
        self.thread.start()

    def close_session(self):
        if self.goal_handle is not None or self.pending_goals:
            self.request_stop()
        self.stop_requested.set()
        self.shutdown_requested.set()


def xyz_text(point):
    return '等待读取' if point is None else f'X  {point[0]:+.2f}     Y  {point[1]:+.2f}     Z  {point[2]:+.2f}  mm'


class CoordinateWindow:
    def __init__(self, session):
        self.session = session
        self.root = tk.Tk()
        self.root.title('机械臂世界坐标 · 起点 → A → B')
        dpi_scale = max(1., float(self.root.tk.call('tk', 'scaling'))/(96/72))
        width = min(round(1080*dpi_scale), self.root.winfo_screenwidth()-140)
        height = min(round(850*dpi_scale), self.root.winfo_screenheight()-180)
        self.root.geometry(f'{width}x{height}')
        self.root.minsize(min(1000, width), min(750, height))
        self.root.configure(bg='#f4f6fa')
        self.root.protocol('WM_DELETE_WINDOW', self.close)
        self.closing = False
        self.revision = 0
        style = ttk.Style(self.root)
        style.theme_use('clam')
        style.configure('TFrame', background='#f4f6fa')
        style.configure('TLabel', background='#f4f6fa', font=('', 11))
        style.configure('TLabelframe', background='#f4f6fa')
        style.configure('TLabelframe.Label', background='#f4f6fa', font=('', 11, 'bold'))
        style.configure('TButton', padding=(10, 7), font=('', 11))
        style.configure('Run.TButton', foreground='white', background='#2164c4')
        shell = ttk.Frame(self.root)
        shell.pack(fill='both', expand=True)
        canvas = tk.Canvas(shell, background='#f4f6fa', highlightthickness=0)
        scrollbar = ttk.Scrollbar(shell, orient='vertical', command=canvas.yview)
        canvas.configure(yscrollcommand=scrollbar.set)
        scrollbar.pack(side='right', fill='y')
        canvas.pack(side='left', fill='both', expand=True)
        outer = ttk.Frame(canvas, padding=18)
        canvas_window = canvas.create_window((0, 0), window=outer, anchor='nw')
        outer.bind('<Configure>', lambda event: canvas.configure(scrollregion=canvas.bbox('all')))
        canvas.bind('<Configure>', lambda event: canvas.itemconfigure(canvas_window, width=event.width))
        header = ttk.Frame(outer)
        header.pack(fill='x')
        ttk.Label(header, text='世界坐标点位操作', font=('', 20, 'bold')).pack(side='left')
        ttk.Button(header, text='打开点动面板', command=self.open_jog).pack(side='right')
        self.status = tk.StringVar(value='正在连接控制器…')
        self.frame = tk.StringVar(value='世界坐标系：等待读取  ·  输入单位：mm  ·  抓取中心 TCP')
        ttk.Label(outer, textvariable=self.status, foreground='#1d4f8f').pack(anchor='w', pady=(8, 2))
        ttk.Label(outer, textvariable=self.frame).pack(anchor='w', pady=(0, 10))

        readouts = ttk.LabelFrame(outer, text='世界坐标读数', padding=10)
        readouts.pack(fill='x')
        self.current = tk.StringVar(value='等待读取')
        self.initial = tk.StringVar(value='等待读取')
        self.saved = tk.StringVar(value='等待读取')
        for row, (label, variable) in enumerate((('当前抓取点', self.current), ('本次起点（固定记录）', self.initial),
                                                ('保存示教原点（模型名义值）', self.saved))):
            ttk.Label(readouts, text=label, width=28).grid(row=row, column=0, sticky='w', pady=3)
            ttk.Label(readouts, textvariable=variable, font=('', 12, 'bold' if row == 0 else 'normal')).grid(
                row=row, column=1, sticky='w', padx=10)
        start_controls = ttk.Frame(outer)
        start_controls.pack(fill='x', pady=8)
        self.capture_button = ttk.Button(start_controls, text='重新记录本次起点', command=lambda: self.command('capture'))
        self.capture_button.pack(side='left')
        self.return_button = ttk.Button(start_controls, text='回本次起点', command=lambda: self.command('return'))
        self.return_button.pack(side='left', padx=8)
        self.home_button = ttk.Button(start_controls, text='回保存示教原点', command=lambda: self.command('home'))
        self.home_button.pack(side='left')

        middle = ttk.Frame(outer)
        middle.pack(fill='x', pady=(0, 8))
        self.entries, self.fill_buttons, self.points = [], [], []
        for column, name in enumerate(('A', 'B')):
            card = ttk.LabelFrame(middle, text=f'目标 {name} · 世界坐标 / mm', padding=10)
            card.grid(row=0, column=column, sticky='nsew', padx=(0, 10))
            middle.columnconfigure(column, weight=1)
            variables = []
            for row, axis in enumerate('XYZ'):
                variable = tk.StringVar()
                variables.append(variable)
                ttk.Label(card, text=axis, width=3).grid(row=row, column=0, pady=3)
                entry = ttk.Entry(card, textvariable=variable, width=14, font=('', 12))
                entry.grid(row=row, column=1, sticky='ew', padx=4, pady=3)
                self.entries.append(entry)
                variable.trace_add('write', self.changed)
            self.points.append(variables)
            button = ttk.Button(card, text='填入当前坐标', command=lambda col=column: self.fill_current(col))
            button.grid(row=3, column=0, columnspan=2, sticky='ew', pady=(7, 0))
            self.fill_buttons.append(button)
        workspace = ttk.LabelFrame(middle, text='理论运动范围 · 模型采样估计', padding=10)
        workspace.grid(row=0, column=2, sticky='nsew')
        ttk.Label(workspace, text='轴        最小值        最大值  / mm').pack(anchor='w')
        self.range_vars = [tk.StringVar(value=axis+'    后台计算中…') for axis in 'XYZ']
        for variable in self.range_vars:
            ttk.Label(workspace, textvariable=variable, font=('', 11, 'bold')).pack(anchor='w', pady=4)
        ttk.Label(workspace, text='按关节限位、当前 TCP 采样。\n盒内点不一定可达，以预检为准。\n姿态固定时范围可能更小。',
                  foreground='#596677', font=('', 10)).pack(anchor='w', pady=(6, 0))

        options = ttk.Frame(outer)
        options.pack(fill='x', pady=3)
        self.orientation = tk.BooleanVar(value=False)
        self.orientation_button = ttk.Checkbutton(options, text='保持本次起点朝向（默认只约束 XYZ）',
                                                  variable=self.orientation, command=self.changed)
        self.orientation_button.pack(side='left')
        ttk.Label(options, text='速度').pack(side='left', padx=(20, 6))
        self.speed = ttk.Combobox(options, values=('25%', '50%', '100%'), state='readonly', width=7)
        self.speed.set('100%')
        self.speed.pack(side='left')
        self.speed.bind('<<ComboboxSelected>>', self.changed)
        ttk.Label(options, text=f'配置限速内，TCP 最高 {TCP_SPEED_LIMIT_M_S*1000:g} mm/s', foreground='#596677', font=('', 10)).pack(side='left', padx=10)
        ttk.Label(outer, text='执行：本次起点 → A（到位）→ B（停止并保持）。按关节路径运动，过程可能绕行；夹爪开口保持。',
                  foreground='#596677', font=('', 10)).pack(anchor='w', pady=(5, 7))

        self.plan = ttk.Treeview(outer, columns=('leg', 'point', 'seconds', 'joint'), show='headings', height=2)
        for col, label, width in (('leg', '运动阶段', 125), ('point', '目标世界坐标 / mm', 395),
                                  ('seconds', '参考时间 / s', 130), ('joint', '最大关节变化 / °', 170)):
            self.plan.heading(col, text=label)
            self.plan.column(col, width=width, anchor='center')
        self.plan.pack(fill='x', pady=5)
        actions = ttk.Frame(outer)
        actions.pack(fill='x', pady=8)
        self.preview_button = ttk.Button(actions, text='① 预检 A、B（不运动）', command=self.preview)
        self.preview_button.pack(side='left')
        self.run_button = ttk.Button(actions, text='② 执行：起点 → A → B', style='Run.TButton', command=lambda: self.command('execute'))
        self.run_button.pack(side='left', padx=10)
        self.stop_button = tk.Button(actions, text='停止并保持  Esc', bg='#b42318', fg='white',
                                     font=('', 12, 'bold'), padx=14, pady=9, command=self.session.request_stop)
        self.stop_button.pack(side='right')
        self.phase = tk.StringVar(value='等待输入；打开面板不会使能或移动机械臂。')
        ttk.Label(outer, textvariable=self.phase, font=('', 11, 'bold')).pack(anchor='w', pady=4)
        self.log = tk.Text(outer, height=5, font=('', 10), wrap='word', state='disabled', bg='white', relief='solid', bd=1)
        self.log.pack(fill='both', expand=True, pady=(5, 0))
        self.root.bind('<Escape>', lambda event: self.session.request_stop())
        self.changed()
        self.root.after(50, self.poll)

    def changed(self, *args):
        self.revision += 1
        self.session.invalidate(self.revision)
        if hasattr(self, 'run_button'):
            self.run_button.configure(state='disabled')

    def command(self, name, **values):
        if self.session.submit(name, **values):
            for entry in self.entries:
                entry.configure(state='disabled')
            self.orientation_button.configure(state='disabled')
            self.speed.configure(state='disabled')
            self.run_button.configure(state='disabled')

    def preview(self):
        self.command('preview', points=[[value.get() for value in row] for row in self.points],
                     keep_orientation=self.orientation.get(), speed_scale=float(self.speed.get().rstrip('%'))/100,
                     revision=self.revision)

    def fill_current(self, column):
        current = self.session.snapshot().get('current')
        if current is not None:
            for variable, value in zip(self.points[column], current):
                variable.set(f'{value:.2f}')

    def note(self, text):
        self.log.configure(state='normal')
        stamp = datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%H:%M:%S')
        self.log.insert('end', stamp+'  '+text+'\n')
        if int(self.log.index('end-1c').split('.')[0]) > 250:
            self.log.delete('1.0', '40.0')
        self.log.see('end')
        self.log.configure(state='disabled')

    def poll(self):
        while True:
            try:
                self.note(self.session.messages.get_nowait())
            except queue.Empty:
                break
        view = self.session.snapshot()
        statuses = {'holding': '已使能保持', 'stopped': '停止并保持', 'moving': '运动中', 'disabled': '已断扭矩',
                    'read_only': '只读，尚未使能', 'fault': '故障，需在点动面板处理'}
        online = view.get('online', False)
        self.status.set(('已连接 · '+statuses.get(view.get('state'), str(view.get('state')))) if online else '等待新鲜反馈 · 操作已禁用')
        self.frame.set(f'世界坐标系：{view.get("frame", "—")}  ·  输入单位：mm  ·  抓取中心 TCP')
        for variable, key in ((self.current, 'current'), (self.initial, 'initial'), (self.saved, 'saved')):
            variable.set(xyz_text(view.get(key)))
        workspace = view.get('workspace')
        if workspace:
            for axis, variable, lo, hi in zip('XYZ', self.range_vars, workspace['minimum_mm'], workspace['maximum_mm']):
                variable.set(f'{axis}      {lo:+8.1f}     {hi:+8.1f}')
        idle = online and view.get('ready', False) and not self.session.busy and not self.closing
        for widget in (self.capture_button, self.return_button, self.home_button, self.preview_button, *self.fill_buttons):
            widget.configure(state='normal' if idle else 'disabled')
        self.run_button.configure(state='normal' if idle and view.get('preview_valid') else 'disabled')
        for entry in self.entries:
            entry.configure(state='disabled' if self.session.busy or self.closing else 'normal')
        self.orientation_button.configure(state='disabled' if self.session.busy or self.closing else 'normal')
        self.speed.configure(state='disabled' if self.session.busy or self.closing else 'readonly')
        self.stop_button.configure(state='normal')
        self.plan.delete(*self.plan.get_children())
        for label, point, seconds, angle in view.get('rows', []):
            self.plan.insert('', 'end', values=(label, ', '.join(f'{v:+.2f}' for v in point), f'{seconds:.1f}', f'{angle:.1f}'))
        phase = view.get('phase', '连接控制器中')
        if view.get('distance') is not None:
            phase += f'  ·  距本阶段目标 {view["distance"]:.2f} mm'
        self.phase.set(phase)
        if self.closing and not self.session.thread.is_alive():
            self.root.destroy()
            return
        self.root.after(100, self.poll)

    def open_jog(self):
        result = subprocess.run(['pgrep', '-f', r'(^|/)desktop_control( |$)'], capture_output=True)
        if result.returncode == 0:
            self.note('电脑点动面板已在运行，请切换到该窗口。')
        else:
            subprocess.Popen(['ros2', 'run', 'arm6_ros2', 'desktop_control'], start_new_session=True)

    def close(self):
        self.closing = True
        self.session.close_session()
        self.phase.set('正在结束本面板任务并保持…')


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--controller', default='/arm6')
    parser.add_argument('--output', type=Path, default=Path('/tmp')/f'arm6_coordinate_session_{time.time_ns()}.json')
    options = parser.parse_args(args)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    session = CoordinateSession(options.controller, options.output)
    window = None
    try:
        window = CoordinateWindow(session)
        session.start()
        window.root.mainloop()
    except KeyboardInterrupt:
        session.close_session()
    finally:
        session.close_session()
        if session.thread is not None:
            session.thread.join()
        session.destroy_node()
        rclpy.try_shutdown()
