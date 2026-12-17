# 硬件参数与标定依据

当前程序为六个旋转关节加一个独立夹爪电机。几何由提供的 SolidWorks 总装标准 DH 表等价转换为 Craig 改进 DH，
电机 ID 按接线记录填写。所有运行配置和代码默认值已统一到实机 A0 标定的 `arm6_calibrated`，与手柄相同。
旧 CAD 编码映射仅保留作离线复现，不用于启动实机。

## 当前保留版本与调试记录

日常启动、点动、A/B 面板、F710 和测试命令统一见 [调试操作命令行.md](../../调试操作命令行.md)。
当前保留 `arm6_calibrated`、CAD 抓取中心 TCP、自由点位初始→A→B 流程，以及直线偏线 20 mm / 终点 5 mm 的独立容差。

| 记录 | 内容 |
| --- | --- |
| [回示教原点](arm6_home_return_2026-12-02.json) | 经用户确认回转空间后分段回位，保留原有限速，最终误差在 3° 原点容差内 |
| [前进对比记录](arm6_forward_comparison_2026-12-02.json) | 终点运动、末端到位修正，以及外部断扭矩中止返回的过程 |
| [前进复测记录](arm6_forward_repeat_2026-12-02.json) | 终点修正后约 2.3 mm，返回修正后约 1.1 mm；当时直线仍使用 5 mm 偏线阈值，约前进 3.3 mm 后被取消 |

上述误差来自编码器与模型回算。历史 JSON 保留当时阈值和结果，不按后续 20 mm 阈值改写，也不表示整段 10 cm 直线已经实机通过。
理论范围是模型采样估计，不是经外部测量确认的全空间包络。

## 速度依据（2026-12-17）

实机电压 12.1–12.3 V。按 ROBOTIS 的 [XM540-W270](https://emanual.robotis.com/docs/en/dxl/x/xm540-w270/) 和 [XH430-W350](https://emanual.robotis.com/docs/en/dxl/x/xh430-w350/) 规格，两款舵机在 12 V 下的空载输出均为 30 rpm（180°/s）。这不是装臂后的安全速度。负载、姿态、加速度和跟随保护都会限制实际速度。

七台电机的 Operating Mode 均为 3，Drive Mode 均为 4，使用时间型运动曲线。Velocity Limit(44) 实读前三台为 128，其余为 130。该寄存器约束 Goal Velocity，不能直接当作当前模式的转速。30 Hz 下驱动设定的 Profile Velocity 为 66 ms，Profile Acceleration 为 16 ms。软件速度见[调试操作命令行](../../调试操作命令行.md)。

## 前三轴历史 CAD 映射（仅用于离线复现）

| 参数 | J1 / ID1 | J2 / ID2 | J3 / ID3 |
| --- | --- | --- | --- |
| 型号 | XM540-W270 | XM540-W270 | XM540-W270 |
| 零位 tick | 3819 | 989 | 2013 |
| 编码方向 | +1 | -1 | -1 |
| 运行下限 tick | 0 | 740 | 1039 |
| 运行上限 tick | 4095 | 2700 | 3347 |
| 速度上限 rad/s | 0.02 | 0.02 | 0.02 |

历史 CAD 配置使用完整 CAD 模型，参数见 [离线归档](arm6_cad_legacy.yaml)。
该配置的基座为总装 CAD 坐标系，保存姿态为关节零位，关节正方向按舵机局部 +Z 右手定则。
上表编码器零位与方向仍为旧记录，不能视为已与该 CAD 姿态对齐。
编码映射为 `q=direction*(tick-zero)*2π/4096`。

限位依据：2026-11-13 根据原始《关节角度限制》记录整理。
ID1 没有记录机械挡块，当前仍为 Mode 3 单圈 0–4095，不采用跨零点或连续旋转逻辑。
ID2 原记录 740–3323，建议不超过 2700；小臂完全收缩时上限 2809，因此统一采用 2700。
ID3 原记录为 1047–3347；2026-11-27 按用户要求用保持姿态重新测量下限，
57 个反馈样本为 1043–1044 tick，当时取最小值 1043。
2026-12-02 用户明确将 ID3 下限改为 1039，当前运行范围为 1039–3347 tick；零位与上限不变。
编码增大与运动学角度增大的方向不必相同，不因“上抬”描述修改符号。

历史配置归档为 [arm6_cad_legacy.yaml](arm6_cad_legacy.yaml)，仅用于离线复现；CAD 零姿态末端位置与球腕几何由
`test/test_arm6_model.py` 检查。历史三轴轨迹文件已删除，旧标定数值及依据保留在此。

## 当前腕部和夹爪标定

2026-12-17 核对了七个电机的型号和运行模式。J1–J3 为 XM540-W270（1120），腕部和夹爪为 XH430-W350（1000），均使用单圈位置模式 3。
腕部按用户对齐的姿态取 60 帧中位数，三轴各自波动不超过 1 tick。前三轴零位和六轴方向保持不变。

| 关节 | 电机 ID | 运行限位（tick） | 零位与方向 |
| --- | --- | --- | --- |
| J4 | 5 | 0–4095 | 2069，方向 +1 |
| J5 | 4 | 880–3200，按用户要求沿用，未重测 | 2017，方向 −1 |
| J6 | 11 | 0–4095 | 2038，方向 +1 |
| 夹爪 | 12 | 711–1991 | 1991 闭合，刻度递减至 711 张开 |

ID5、ID11 不跨零点或累计多圈。夹爪行程 1280 tick，`gripper_wraps_zero=false`。
全开 60 帧均为 711，刚好闭合 60 帧为 1990–1991，采用中位数 1991。参见[本次实测摘要](arm6_reassembly_pose_2026-12-17.json)和[姿态核对图](arm6_current_pose_2026-12-17.png)。

CAD 腕部三轴交于同一腕心，保存姿态 J4/J6 共线；J3 的轴间距 0.0077 mm 按原表保留。
夹爪转接件 CAD 原点位于腕心沿 J6 正方向 73.5 mm 处，已计入 `d6`。
2026-12-02 按用户提供的 SolidWorks 总装计算，将抓取中心定义为两片夹指内侧平坦夹持面中心的中点。
其第六帧局部坐标为 `[+2.33,-12.79,+120.00]` mm，已写入两份运行 YAML 与代码默认值；工具姿态偏移保持零。
120 mm 从转接件原点沿局部 +Z6 起算，不能再叠加已有的 73.5 mm。该数值为用户提供，本次未重新解析总装。
夹爪完整开口 0.06 m 仍为占位值，需测量实际最大开口宽度后替换。
旧跨零行程只用于复现历史数据，不适用于本次安装。

## 用户示教原点

2026-11-27 用户手动摆放并确认后，读取六轴原点为
`[3372,992,1249,1063,1250,2487]` tick，对应 ID `[1,2,3,5,4,11]`。
当时的待机姿态由 `home_ticks` 保存，`home_confirmed`、`home_on_enable` 为 true；当前默认 `home_on_enable=false`。
使能先保持当前位置，再按关节限速回程，夹爪保持实测开口。
此示教位独立于 CAD 零姿态，不更改 `zero_ticks`；回程路径仍需在实物环境中验证。

2026-11-27 用户说明旧零位和方向尚未按 CAD 确认，并提供了折叠待机姿态照片。
该照片与旧映射推算的接近伸直状态不一致，先前模型下的可达性结论需在重新标定后重算。
照片对应的稳定反馈保存于 [标定待办参考数据](encoder_calibration_pending.json)，
只作为待机参考，不能直接代替 CAD 零姿态读数。

2026-12-17 按 J4/J5/J6 零位变化 −1021、−9、−1572 tick 换算原示教姿态。
当前示教原点为 `[3449,1227,1416,2141,1813,2038]`，见[用户原点记录](user_origin.json)。
模型换算保留原示教关节角。本次未执行实机回位。

## 实机标定配置

2026-11-28 的实机试验采用 [arm6_calibration.yaml](../../src/arm6_ros2/config/arm6_calibration.yaml)。
该配置现已作为默认启动配置，`arm6.yaml` 与代码默认值同步为相同参数。它使用 `arm6_calibrated` 基座、实物参考姿态 A0 和实测关节方向。
DH 的 `a`、`d`、`alpha` 来自 CAD，参考角由实物姿态确定。示教回位沿用 `user_origin.json` 的六轴刻度。
该次历史试验的模型末端点为夹爪转接件中心；当前配置已更新为上述 CAD 抓取中心，实机配置使能后原地保持。

[实机标定记录](arm6_calibration_2026-11-28.json) 保存 A0、腕部验证姿态、六轴参数与 30 mm 复测的起止读数。
复测通过逆解预检，执行结束时报到位超时。结束后的偏差用于后续排查。

当前实机 `zero_ticks=[1971,977,2035,2069,2017,2038]`，方向为 `[1,1,-1,1,-1,1]`。
上次重装的[历史采样](arm6_reassembly_pose_2026-12-02.json)和带日期的原始记录保留当时参数。

## 断扭矩后 ID11 计数多一圈导致使能拒绝

2026-12-02 面板报 ID11 保持目标 3579、回读 7675，二者相差 4096 tick。
Mode 3 断扭矩时仍可累积多圈计数，程序在上扭矩前因保持目标回读不一致而拒绝使能。
确认七轴均已断扭矩、ID11 Startup Configuration 为 0 后，仅重启 ID11，
恢复原 PID、输出及 profile 的 RAM 设置，再写入并三次回读实际单圈保持位置；
整个修复未发送上扭矩或运动命令，也未修改 EEPROM、零位或运行限位。
详见[计数修复记录](arm6_enable_counter_repair_2026-12-02.json)。
驱动遇到同类整圈差值现会给出具体复位提示，仍保留严格的保持目标核验，不自动重启电机。
计数归零行为见 [ROBOTIS XH430-W350 官方说明](https://emanual.robotis.com/docs/en/dxl/x/xh430-w350/#present-position132)。

## 离线复现直线逆解失败

用[折叠姿态原始读数](encoder_calibration_pending.json)和归档 `arm6_cad_legacy.yaml`，沿旧模型的水平径向向外规划 100 mm，
保持末端朝向和开口。旧编码映射将该姿态算得接近伸展上限，逐毫米逆解在第 **3.0 mm** 无法继续。
这是旧映射的离线复现，与实机标定配置下的 30 mm 终点到位超时属于不同测试现象。

在仓库根目录运行以下代码，只加载模型并调用规划函数。

```bash
source /opt/ros/jazzy/setup.bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH="$PWD/src/arm6_ros2${PYTHONPATH:+:$PYTHONPATH}" python3 - <<'PY'
import json
from pathlib import Path

from arm6_ros2.config import load_parameters
from arm6_ros2.forward_line_test import forward_plan
from arm6_ros2.model import ArmModel

record = json.loads(Path('docs/hardware/encoder_calibration_pending.json').read_text())
model = ArmModel(load_parameters('docs/hardware/arm6_cad_legacy.yaml'))
try:
    forward_plan(model, model.decode(record['measured_ticks']), 'radial', 0.005)
except ValueError as error:
    print(error)
    if 'unreachable at 3.0 mm of 100 mm' not in str(error):
        raise
else:
    raise SystemExit('Expected the reference path to fail at 3.0 mm')
PY
```

## 原始资料

本地原始文件 `关节角度限制.docx` 和 `机械臂图片.jpg` 已移入本目录，保留作后续机械测量参考，
不属于程序依赖，按 `.gitignore` 规则不提交 Git。硬件说明和关键标定数值随源码提交。
