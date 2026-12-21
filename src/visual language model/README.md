# D435i 腕部相机与圆柱抓放

按[分阶段科研任务清单](六轴机械臂与VLA分阶段科研任务清单.pdf)推进。采集和标定工具只读，实机抓放使用下方的独立入口。实验数据保存在工作区根目录的 `camera_runs/`，由 Git 忽略。

## 步骤 09 · 颜色分割与 YOLO

见[离线回放、只读采集和微调说明](步骤09.md)。`step09.py` 可在同一组 RGB-D 上对照两种方法，输出掩膜和三维观测。当前专用权重仅覆盖红色圆柱。红蓝方块实验使用[传统方法基线记录模板](step09_baseline.csv)。

## 圆柱抓放

先启动相机，用点动面板将已使能的机械臂停在俯视观察位。使用原腕部安装、640×480 彩色对齐深度、直径 36.4 mm 的直立红色圆柱和约 80 mm 内径的胶带圈。画面左侧留出裸桌面，圆柱顶面和空圈同时可见。以下命令从工作区根目录预览 YOLO 抓放。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export YOLO_OFFLINE=true YOLO_CONFIG_DIR="$PWD/camera_runs/step09/config"
weights="$PWD/camera_runs/step09/training/cylinder/weights/best.pt"
.venv-yolo/bin/python 'src/visual language model/pick_place.py' --yolo-weights "$weights"
```

默认只定位并预检八段轨迹。确认现场净空、可随时使用面板停止并保持后，给同一命令加 `--execute` 才会执行一次抓放。省略 `--yolo-weights` 可单独运行传统颜色法。轨迹记录与撤爪照片写入 `camera_runs/auto_pick/cycle_*.json` 和同名 PNG。

### 一次抓放的执行顺序

1. [目标分割](target_segmentation.py) 用 YOLO 实例掩膜和颜色选出唯一的红圆柱。[几何定位](pick_geometry.py) 用深度拟合桌面、圆柱顶面和圈口。YOLO 无有效目标时停止。
2. [抓放入口](pick_place.py) 先预检八段轨迹。执行前在同一观察位复拍，核对本轮目标和六轴位置。每次启动都重新定位，不读取旧试验坐标。
3. 张爪并到达预抓取位。YOLO 模式下用近位裸桌面校正高度。接近到离桌 40 mm 后看红色轮廓，最后一次下探至 13 mm。这里的高度指夹持中心沿桌面法线的模型距离，参数为 `GRASP_HEIGHT_MM`，不代表指尖净空。
4. [控制器](../arm6_ros2/arm6_ros2/node.py) 检测到闭爪受阻后，抓放程序核对编码器开度。试提至 28 mm、抬高至 105 mm，结合夹爪读数和红色轮廓判断有无滑移。上升阶段按位置反馈有限补紧，详见[夹取接口](../arm6_ros2/README.md#独立夹取接口)。
5. 搬到圈口上方，复查夹持和圈心，再降至 29 mm、分步松爪、上撤 80 mm 并拍照。程序完成表示动作序列结束，入圈结果仍需用照片或复测确认。

## 启动

在工作空间根目录开两个终端。如果已有 `/camera/camera` 发布三路消息，跳过终端一。

```bash
# 终端一
bash "src/visual language model/start_camera.sh"
```

```bash
# 终端二
source /opt/ros/jazzy/setup.bash
cd "src/visual language model"
python3 d435i_probe.py --self-test
python3 d435i_probe.py
```

本机用 APT 下载的 ROS Jazzy 驱动和运行库解压在 `install/rs-local/`，启动脚本优先使用系统安装。清理 install 会移除本地副本。新环境可按下列命令安装依赖，面板还用到 Tk 和 Pillow。

```bash
sudo apt install ros-jazzy-realsense2-camera ros-jazzy-cv-bridge ros-jazzy-message-filters \
    python3-opencv python3-numpy python3-tk python3-pil.imagetk
```

## 步骤 01 · 同步检查与存档

- 在终端二用 `ros2 topic list | grep camera` 检查 `color/image_raw`、`aligned_depth_to_color/image_raw`、`color/camera_info`。前缀默认为 `/camera/camera`，单层命名空间加 `--prefix /camera`。驱动打开同步和深度对齐，两路均设 640×480、30 Hz。
- 面板显示同步频率和当前帧有效比例。勾选“显示深度”可切换预览，黑色代表无效，色标在 1 m 处截断。保存始终保留原始彩色图和无损深度。按 R 清空选点并恢复实时，Q 退出面板，驱动单独用 Ctrl+C 停止。
- 用 `python3 d435i_probe.py --capture` 收满 150 组后保存一组。三个时间戳、尺寸、坐标系必须一致。Hz 由消息时间戳计算。无图时检查话题前缀、时间戳、frame_id 和 `ros2 topic info -v` 的可靠性设置。本机用 RELIABLE，发布端为 BEST_EFFORT 才加 `--best-effort`。
- `color.png` 用于定位，`aligned_depth_mm.png` 用 16 位毫米保存，读取用 `cv2.IMREAD_UNCHANGED`。若上游为 32FC1 米，则换算成毫米并保存为浮点 NPY。内参、畸变、时间和频率在 `camera_info.json`。

## 步骤 02 · 点选和尺量

1. 将两枚标记放在哑光板上，实测中心距。棋盘可用同一行的两个角点，跨 5 格要数 6 个交点。把独立实体方块也放在画面内。
2. 先选“平面”并点图，再选“方块”并点顶面。首次有效点会定格。依次选择 A、B 并点两标记，输入尺量毫米数，点“保存对照”。结果在会话目录的 `distances.csv` 和各组 `points.json`。切回实时清空未保存的点。
3. 各点取 5×5 邻域有效深度中位数，剔除非正、非有限及 16 位饱和值。避开边缘和前后景交界。先处理彩色畸变，再计算光学系坐标，X 右、Y 下、Z 前。两点用三维欧氏距离，偏差为相机值减尺量值。参数或尺寸有疑问时保留原始值，不能直接换算到基座。

## 步骤 03 · 每组 60 帧

使用同一易辨目标，在小、中、大三种开度下分别测远、中、近。通过已有点动面板由操作者调整，或在固定相机前挪动目标。避开夹指和线缆，等完全静止后再采。记录真实开度刻度及位置，勿用倾斜板上不同像素替代同一目标的三次摆位。

1. 回到“实时”，每组重新点击同一目标。选择开度、距离和指尖遮挡，点“开始记录 60 帧”。R 取消本组。若目标完全遮住，只能标记预计位置，不能将前景深度当作目标深度。
2. 查看 `stability.csv` 和每组 `samples.csv`。有效数按邻域有测量值的帧计算，σZ 用有效帧总体标准差，少于 2 帧留空。遮挡需人工判断。面板矩阵显示每格最近一次有效帧数，重测保留历史。
3. 对比各开度下同一目标的有效率、波动和遮挡，再确定满足任务精度的最近稳定观测位。只有目标和相机相对位置可解释时才可复用结果。当前姿态的有效深度不能当作抓取安全距离。

需要离线反复选点时，在终端二执行以下命令。连拍额外记录首尾图、60 帧深度和时间戳，以及可用的 `/arm6/encoder_ticks` 接收时间和七个刻度。编码器消息无图像时间戳，仅用于核对静止情况。

```bash
python3 d435i_probe.py --burst
# 用上一步输出的目录替换下方路径
python3 analyze_burst.py /path/to/wrist_record 320 240
```

同一像素的复查结果写入该记录目录下的 `point_320_240.json` 和 `point_320_240.csv`。检查首尾图、刻度范围及时间戳，排除移动、掉线和误点。

## 步骤 04 · 固定标定板与时间配对

连拍命令 `--burst` 在当前 30 Hz 配置下选取相邻间隔小于 50 ms 的 60 帧，保留首尾彩色图和全部深度。每个图像时间戳对应的 `pose_matches.json` 条目记录同时间戳的 `/arm6/joint_states` 与 `/arm6/tcp_pose` 最近邻，`dt_ms` 为机械臂时间减图像时间，未收到成对消息时 `robot_ns` 为空。配对不代表硬件同步。采集前固定棋盘，检查首尾图和关节静止性，确认同一原点与方向，再从不同腕姿各留一组。移动棋盘做的远、中、近测试不可混入手眼标定。参见[坐标系与单位](坐标系与单位.md)。

## 棋盘尺度复核

本次棋盘以连续 5 格实测 75 mm 为基准，平均格距 15.0 mm。面板测距时在同一行或列选第 1 和第 6 个连续内角点，在「尺量 mm」填 75。以下命令从工作空间根目录运行，替换目录即可复查其他含棋盘的存档。

```bash
python3 "src/visual language model/check_board_scale.py" camera_runs/scale_1797481030736432129 --pitch-mm 15.0
```

支持面板保存的 16 位深度图及本次含原始深度和外参的同步样本。脚本仅用彩色角点和给定格距求棋盘位姿，筛选至少 16 个内点且重投影均方根误差不超过 1 px 的拟合。它在样本目录写入或更新 `board_check.json` 和 `board_check.csv`。比值为各有效角点的对齐深度除以棋盘预测深度后取中位数，接近 1 表示两者一致。该值用于排查误差，不能直接作为全局修正系数。

## 步骤 05 · 固定板手眼采集

本次固定板会话可从工作空间根目录恢复。打开已有面板时无需重复启动。板、基座或相机安装有变动时，去掉 `--session` 参数新建会话，避免混合不同的固定关系。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 "src/visual language model/handeye_panel.py" --session camera_runs/handeye_20261217_fixed01
```

1. 保持棋盘和底座固定、夹爪开度不变。只用点动面板手动换姿态，确保线缆、桌面和夹指有余量。实时取景看腕部视觉窗口。保持棋盘内角点阵列可见，避免倒置。尽量覆盖不同方向的转动，多次只绕同一轴转动会使手眼解算退化。
2. 静止后点「采集 60 帧」。采集窗口显示快照。确认青圈指向棋盘从左第 4 列、从下第 7 行的同一内角点，红轴向右、绿轴向下。若方向或位置不符，点「不收录」。本工具按本次 8×11 内角点、15 mm 格距的棋盘处理，首尾两行不参加拟合。
3. 预先安排 15–25 组标定姿态及另 5 组留出姿态，按计划点「存标定组」或「存验证组」。`fit/` 用于求解，`validation/` 仅用于最终验证。各 JSON 的 `source` 相对于 `camera_runs/`，指向原始采集。被拒绝或未确认的采集不会增加计数。
4. 采集程序按本次实验设置初筛。首帧时间差绝对值不超过 20 ms，全段不超过 40 ms，至少 45 个不同机器人时间戳。单轴角度变化不超过 0.0062 rad，开口变化不超过 0.25 mm。角点重投影 RMS 不超过 1 px，首尾角点位移第 95 百分位不超过 1.5 px，与已收录末端方向相差至少 2°。这些是本次采集筛选值，不能替代全组姿态多样性检查或留出验证。面板不解算、不下发外参。

### 步骤 05–06 · 离线求解与独立验证

在工作空间根目录运行。需要 NumPy、SciPy 和 OpenCV。第一条命令只读取 `fit/` 并打印结果。首次解已保存，复做新实验可用 `--output 新文件路径` 保存，程序拒绝覆盖已有文件。

```bash
session=camera_runs/handeye_20261217_fixed01
python3 "src/visual language model/solve_handeye.py" "$session"
# 收录独立验证姿态后，保持原棋盘、基座和安装关系，用首次解复核
python3 "src/visual language model/solve_handeye.py" "$session" --validate "$session/initial_15.json"
```

验证只读取 `validation/` 与指定的首次解，按拟合组固定的棋盘参考计算每组偏差，不重新拟合或移动参考点。检查 `n` 是否达到 5，核对 `delta_B_mm` 三轴方向及 `distance_mm`。拟合组内的 `loo_error_mm` 是逐组留一预测偏差，不能计入独立验证。若棋盘或底座移动，原棋盘参考失效。相机与末端的安装关系改变后必须重新求解。

### 棋盘重新摆放后验证

保持相机相对末端的安装关系。每次重新摆板都使用独立会话。先固定棋盘和底座，在点动面板手动调整并停稳，核对角点方向，先存 1 组新参考，再存 5 个不同腕姿的验证组。若中途挪板，另开会话。下面的采集命令需要先启动机械臂反馈和相机。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
session=camera_runs/handeye_20261218_check01
python3 "src/visual language model/handeye_panel.py" --session "$session" --new-board
python3 "src/visual language model/solve_handeye.py" "$session" --validate camera_runs/handeye_20261217_fixed01/initial_15.json
```

存在 `reference/` 时，程序要求其中恰有一组，用该组的 `T_B_E @ T_E_C @ T_C_P` 代替旧板位参考。冻结的 `T_E_C` 不变。参考组不计入 5 组验证，其测量误差会影响全部偏差。结果只检验跨姿态一致性，绝对定位精度需独立基准。

### 步骤 07 · 静态目标离线预检

`hover_preflight.py` 使用已保存的 60 帧深度、首帧角点或人工选取的像素、同期关节反馈和冻结外参，计算 `T_B_E @ T_E_C`。每个点独立检查起点、悬停点、返回起点的两段路径。脚本不连接串口，不向 ROS 发送命令。

下面的命令复算 12 月 19 日的遮挡样本。两点在可见红色区域，不能代表完整圆心。沿基座 +Z 偏置 100 mm 是离线测试条件，未验证实物净空。

```bash
PYTHONPATH=src/arm6_ros2 python3 "src/visual language model/hover_preflight.py" \
  camera_runs/hover_20261219_01/raw/wrist_20261219_135447_213535 \
  camera_runs/handeye_20261217_fixed01/initial_15.json \
  --pixel 389 363 --pixel 401 360 --direction 0 0 1 --distance-mm 100
```

`linear_ik` 复用机械臂模型的固定朝向直线逆解和分支检查。`joint_interpolation` 单独复用坐标面板 25% 速度档，固定端点朝向并检查往返关节轨迹，记录 TCP 相对线段的最大偏离。两种路径不能互相替代。脚本未检查碰撞、线缆余量或实际夹持中心。悬停点和实测目标点分开保存，均不可直接作为执行指令。改变任一姿态、目标或安装关系后，应使用新数据复算。

重新摆放后的红色圆柱示例可从工作空间根目录执行 `python3 camera_runs/hover_20261219_01/review_red.py` 复核。该脚本只适配当前存档的图像区域，复算圆心缺测比例、两处有效表面点的预检和多高度诊断。测量详情见 `camera_runs/实验记录.md`。本次预检未通过。

### 直立红色圆柱自动定位

在工作区根目录执行下面的命令。实时模式订阅当前相机和控制器，采集一组 60 帧，结果放在对应的 `camera_runs/auto_pick/wrist_*/detection.json`。脚本不会使能机械臂或下发运动。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 'src/visual language model/find_cylinder.py' --live
```

复算已有记录时传入采集组目录，支持多个目录。默认外参使用 12 月 17 日的固定板拟合结果，可由 `--fit` 指定。复算会由 `check_pose_pairs.review` 更新采集组里的 `pose_review.json`。

```bash
PYTHONPATH=src/arm6_ros2 python3 'src/visual language model/find_cylinder.py' \
  camera_runs/hover_20261219_01/raw/wrist_20261219_151456_933488 \
  camera_runs/hover_20261219_01/raw/wrist_20261219_153628_927368
```

当前参数针对桌面上直立的直径 36.4 mm、高约 20 mm 的红色圆柱。脚本比较首尾彩色图轮廓，在 60 帧中检查轮廓中心深度，利用周围深度点拟合支撑平面。首尾轮廓中心移位超过 2 px、中心有效深度不足 48 帧、外形或支撑面不符时，结果为 `unavailable`，原因见 `reason`。没有检测到目标时不沿用过去的位置。

`observed` 下的 `top_estimate_B_mm` 是轮廓中心像素的深度反投影，经外参和关节模型换算为基座毫米。侧壁可见时，轮廓中心可能偏离顶面圆心。输出仅用于复测与定位分析，未验证实体指尖、夹持力、运动净空或放置位置。
