# 六轴机械臂与独立末端夹爪 · ROS 2 Jazzy

本仓库只维护 `arm6_ros2` 实机控制包：J1–J6 的电机 ID 依次为 `[1,2,3,5,4,11]`，另加一个独立夹爪电机。
夹爪 ID 为 12，闭合 1991 tick，沿刻度递减至 711 tick 张开，单圈不跨零；实际开口宽度仍待标定。
几何由 SolidWorks 总装的标准 DH 表等价转换为 Craig 改进 DH。所有运行入口统一使用实机标定坐标系 `arm6_calibrated`，
与手柄相同，关节参考角和编码零位来自实物 A0 姿态。2026-12-17 复标后六轴零位为 `[1971,977,2035,2069,2017,2038]` tick。默认启动加载 `arm6_calibration.yaml`，
`arm6.yaml` 和代码默认值保持相同参数。TCP 为两片夹指内侧平坦夹持面中心的中点，相对第六帧偏移 `[2.33,-12.79,120.00]` mm（用户提供的 CAD 结果）。

- [安装、配置与操作](src/arm6_ros2/README.md)
- [日常调试操作命令：点动、世界坐标面板、手柄与测试](调试操作命令行.md)
- [代码阅读：每个文件的用途和调用关系](代码阅读.md)
- [硬件、标定记录与直线逆解复现](docs/hardware/README.md)

## 安装与启动

在工作空间根目录执行：

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select arm6_ros2 --symlink-install
source install/setup.bash
ros2 launch arm6_ros2 arm6.launch.py device:=/dev/ttyUSB0 baud_rate:=1000000
```

DYNAMIXEL SDK 使用系统依赖 `ros-jazzy-dynamixel-sdk`，仓库不再包含上游多语言源码和示例。
当前机器若未安装 SDK，先运行上述 `rosdep install`；也可执行：

```bash
sudo apt install ros-jazzy-dynamixel-sdk
```

启动后只读七个电机的反馈，不自动上扭矩。在另一个已加载环境的终端打开电脑点动面板，确认反馈后点击“使能保持”：

```bash
ros2 run arm6_ros2 desktop_control
```

默认使能后原地保持，不自动回原点；夹爪保持当前开口。
当前用户示教原点为 `[3449,1227,1416,2141,1813,2038]` tick（ID1/2/3/5/4/11），可通过面板单独回位。
[实机标定配置](src/arm6_ros2/config/arm6_calibration.yaml) 已作为默认配置。
回原点按用户要求允许每轴 3° 误差，已在范围内时保持当前位置。
该原点独立于 CAD 编码零位；当前沿用实机配置的标定确认状态，TCP 已采用用户提供的 CAD 抓取中心，实物一致性待复核。
当前程序不包含碰撞规划，回程路径需在实物环境中验证。

电脑点动面板以用户当前示教姿态为相对 0°，可做六轴单独点动、夹爪位置开合、回用户原点、停止和扭矩控制。
这些手动编码器操作不要求实物摆成 CAD 图；CAD 姿态仅用于另行建立末端几何映射。
键盘点动默认关闭，勾选后数字 1–6 选轴，左右方向键减/加刻度，Esc 停止并保持。

世界坐标 A、B 点位面板：`ros2 run arm6_ros2 coordinate_control`。
输入 `arm6_calibrated` 下的绝对 XYZ（mm），先预检，再执行本次起点 → A → B 并在 B 保持；过程不要求直线。
面板显示当前与初始 TCP 世界坐标，以及按模型和关节限位采样的理论范围估计。

已采集 F710 映射后，可用 `ros2 run arm6_ros2 gamepad_control` 打开手柄控制窗口。
先回中并点击启用，再按住 LB：左摇杆控制腕部 XY 平移，按住 A 时改为 Z 升降；
XY 平移只驱动 J1–J3。右摇杆上/下控制夹爪开/合，松开 LB 后短按 A 选择 J4/J5/J6，
再按住 LB 用十字键上/下单独转动所选腕关节。B 停止并关闭手柄输入。
推杆保持多久就持续运动多久，偏转越大速度越快，回中或松开 LB 停止，到限位停止。
腕部平移要求关节与几何标定已确认；连续运动不再按小步等待到位，手柄保持启用。
短暂掉线恢复后摇杆回中即可继续，无需反复点击启用。
实际按键及启动驱动步骤见包内 F710 操作说明。

组合实机测试入口：`ros2 run arm6_ros2 forward_comparison_test`，依次执行前方 10 cm 终点运动（过程不要求直线）、返回本次起点、同段 10 cm 直线运动（朝向可变化）。
直线偏线停止阈值为 20 mm，TCP 终点到位容差为 5 mm。单项直线入口保留为 `ros2 run arm6_ros2 forward_line_test`。
两者均发送真实轨迹，详见包内操作说明。

## 目录

```text
src/arm6_ros2/       唯一 ROS 包：实机控制、运动学、轨迹、配置、启动与测试
代码阅读.md          按文件解释代码及阅读顺序
docs/hardware/      前三轴标定依据与本地原始硬件资料
```

当前包保留实机入口及离线回归测试。`build/`、`install/` 和 `log/` 是本地生成目录，运行中的控制器和面板使用当前安装。
