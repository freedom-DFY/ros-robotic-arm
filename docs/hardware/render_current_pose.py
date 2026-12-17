"""Render the recorded reassembly pose from exact modified-DH joint transforms.

Run from any directory with the arm6_ros2 package on PYTHONPATH.
This is an offline plot: it never imports ROS or opens a hardware connection.
"""
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
from matplotlib.patches import FancyBboxPatch
import numpy as np

from arm6_ros2.config import load_parameters
from arm6_ros2.model import ArmModel

ROOT = Path(__file__).resolve().parents[2]
OUT = Path(__file__).resolve().parent
record = json.loads((OUT/'arm6_reassembly_pose_2026-12-17.json').read_text())
params = load_parameters(ROOT/'src/arm6_ros2/config/arm6_calibration.yaml')
model = ArmModel(params)
ticks = record['measured_ticks']
state = model.decode(ticks)
chain = model.chain(state[:6])
points = np.array([t[:3, 3]*1000 for t in chain])
rotation = chain[-1][:3, :3]
tcp = model.forward(state[:6])[:3, 3]*1000
font = FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
plt.rcParams.update({'font.family': font.get_name(), 'axes.unicode_minus': False,
                     'font.size': 11, 'text.color': '#1c3048',
                     'axes.labelcolor': '#577089', 'xtick.color': '#708297',
                     'ytick.color': '#708297', 'svg.fonttype': 'none'})
NAVY, TEAL, ORANGE = '#233c5b', '#168c91', '#e89b39'
fig = plt.figure(figsize=(16, 10), facecolor='#f5f8fc')
fig.text(.045, .935, '当前模型理解的机械臂姿态', fontsize=25, weight='bold')
fig.text(.045, .892, '依据 2026-12-17 已保存的稳定编码器快照回算 · arm6_calibrated',
         fontsize=12, color='#61748c')
fig.text(.95, .94, '姿态核对图', ha='right', fontsize=12, color=TEAL)
fig.text(.95, .91, '长度单位：mm', ha='right', fontsize=10, color='#61748c')


def cylinder(ax, start, end, radius, color, alpha=1):
    direction = np.asarray(end)-start
    length = np.linalg.norm(direction)
    if length < 1e-6:
        return
    direction /= length
    helper = np.eye(3)[np.argmin(np.abs(direction))]
    u = np.cross(direction, helper)
    u /= np.linalg.norm(u)
    v = np.cross(direction, u)
    theta = np.linspace(0, 2*np.pi, 32)
    centers = np.linspace(start, end, 2)
    surface = centers[:, None, :] + radius*(np.cos(theta)[None, :, None]*u
                                           + np.sin(theta)[None, :, None]*v)
    ax.plot_surface(surface[:, :, 0], surface[:, :, 1], surface[:, :, 2],
                    color=color, linewidth=0, shade=True, alpha=alpha)


def sphere(ax, center, radius, color):
    u, v = np.meshgrid(np.linspace(0, 2*np.pi, 28), np.linspace(0, np.pi, 16))
    ax.plot_surface(center[0]+radius*np.cos(u)*np.sin(v),
                    center[1]+radius*np.sin(u)*np.sin(v),
                    center[2]+radius*np.cos(v), color=color, linewidth=0, shade=True)


ax = fig.add_axes([.025, .235, .59, .62], projection='3d', facecolor='#f5f8fc')
ax.set_proj_type('ortho')
ax.view_init(elev=23, azim=-36)
for x in np.arange(-50, 351, 50):
    ax.plot([x, x], [-115, 155], [0, 0], color='#dfe7ee', lw=.65)
for y in np.arange(-100, 151, 50):
    ax.plot([-60, 350], [y, y], [0, 0], color='#dfe7ee', lw=.65)
cylinder(ax, np.array([0., 0., -6]), np.array([0., 0., 10]), 48, '#9facbd')
cylinder(ax, points[0], points[1], 19, '#899ab0')
cylinder(ax, points[2], points[3], 12, NAVY)
cylinder(ax, points[3], points[4], 11, TEAL)
cylinder(ax, points[4], points[6], 10, ORANGE)
for index, color in [(2, '#71869c'), (3, '#71869c'), (4, '#536e88')]:
    sphere(ax, points[index], 20 if index != 4 else 18, color)
ax.scatter(*points[6], s=38, color=ORANGE, depthshade=False)
ax.plot([points[4, 0], points[4, 0]], [points[4, 1], points[4, 1]],
        [0, points[4, 2]], ls='--', color='#b4c2d1', lw=.9)

# Frame arrows depict the model's actual tool orientation. No unmeasured jaw
# outline or finger length is added beyond the calibrated adapter center.
for col, color, label in [(0, '#ca6269', '工具 +X'), (1, '#669759', '工具 +Y'),
                           (2, TEAL, '夹爪轴线 +Z')]:
    vector = rotation[:, col]*55
    ax.quiver(*points[6], *vector, color=color, linewidth=2, arrow_length_ratio=.16)
    at = points[6]+vector*1.15
    ax.text(*at, label, color=color, fontsize=9)
for vector, label in [(np.array([65, 0, 0]), '+X'),
                       (np.array([0, 65, 0]), '+Y'), (np.array([0, 0, 65]), '+Z')]:
    ax.quiver(0, 0, 0, *vector, color='#8799af', arrow_length_ratio=.15, linewidth=1)
    ax.text(*vector*1.45, label, fontsize=9, color='#708297')
ax.text(*points[2]+np.array([-25, -25, 12]), 'J1 / J2', fontsize=10, ha='right')
ax.text(*points[3]+np.array([30, 28, -15]), 'J3 肘关节', fontsize=10)
ax.text(*points[4]+np.array([-28, -20, 6]), 'J4 / J5 / J6\n共腕心',
        fontsize=10, ha='right', linespacing=1.5)
ax.text(*points[6]+np.array([-30, -18, 15]), '夹爪转接件中心', fontsize=10, ha='right')
ax.set_xlim(-65, 365)
ax.set_ylim(-90, 320)
ax.set_zlim(-10, 575)
ax.set_box_aspect((430, 410, 585))
ax.set_axis_off()
fig.text(.065, .83, '01  三维关节骨架', fontsize=13, weight='bold')
fig.text(.065, .245, '球形关节与连杆粗细仅作示意；轴心坐标与夹爪方向按模型计算。',
         fontsize=9, color='#61748c')

side = fig.add_axes([.66, .47, .29, .37], facecolor='white')
side.set_title('02  基座 X–Z 侧视投影', loc='left', fontsize=13, weight='bold', pad=14)
for a, b, color in [(0, 2, '#8799af'), (2, 3, NAVY), (3, 4, TEAL), (4, 6, ORANGE)]:
    side.plot(points[[a, b], 0], points[[a, b], 2], color=color, lw=7,
              solid_capstyle='round', zorder=3)
for i in (2, 3, 4):
    side.scatter(points[i, 0], points[i, 2], s=95, color='#71869c', zorder=4)
side.plot([points[6, 0], tcp[0]], [points[6, 2], tcp[2]], ls='--', color=ORANGE)
side.scatter(*tcp[[0, 2]], s=38, color=ORANGE, zorder=4)
side.annotate('TCP', xy=tcp[[0, 2]], xytext=(8, 0), textcoords='offset points', color=ORANGE)
z_end = points[6]+rotation[:, 2]*49
side.annotate('', xy=z_end[[0, 2]], xytext=points[6, [0, 2]],
              arrowprops={'arrowstyle': '-|>', 'color': TEAL, 'lw': 2})
side.annotate('大臂近水平', xy=(points[2, [0, 2]] + points[3, [0, 2]]) / 2, xytext=[180, 95], fontsize=10,
              arrowprops={'arrowstyle': '-', 'color': '#8799af'})
side.annotate('小臂向上', xy=points[4, [0, 2]]*.68+points[3, [0, 2]]*.32,
              xytext=[182, 230], fontsize=10,
              arrowprops={'arrowstyle': '-', 'color': '#8799af'})
side.text(195, 435, '夹爪朝上', color=TEAL, fontsize=10)
side.set_xlim(-40, 360)
side.set_ylim(-10, 575)
side.set_aspect('equal', adjustable='box')
side.set_xlabel('X / mm', fontsize=9)
side.set_ylabel('Z / mm', fontsize=9)
side.grid(alpha=.25, color='#9aacbf', lw=.6)
side.spines[['top', 'right']].set_visible(False)
for spine in side.spines.values():
    spine.set_color('#c9d5e0')

upper = points[3]-points[2]
fore = points[4]-points[3]
upper_angle = np.degrees(np.arctan2(upper[2], np.linalg.norm(upper[:2])))
fore_angle = np.degrees(np.arctan2(fore[2], np.linalg.norm(fore[:2])))
fig.text(.655, .39, f'大臂仰角   {upper_angle:+.1f}°     小臂仰角   {fore_angle:.1f}°',
         fontsize=12, weight='bold')
fig.text(.655, .347, '抓取中心 TCP（基座坐标）', fontsize=11, color='#61748c')
fig.text(.655, .313, f'X {tcp[0]:.1f}     Y {tcp[1]:.1f}     Z {tcp[2]:.1f} mm', fontsize=14)
fig.text(.655, .265, '已计入第六帧到夹指抓取中心的 CAD 偏移。',
         fontsize=9, color='#61748c')

fig.text(.045, .198, '03  六轴读数与模型关节角', fontsize=13, weight='bold')
degrees = np.degrees(state[:6])
for i in range(6):
    x = .045+i*.154
    fig.add_artist(FancyBboxPatch((x, .061), .139, .111,
        transform=fig.transFigure, boxstyle='round,pad=0.008,rounding_size=0.008',
        facecolor='white', edgecolor='#dfe7ef', linewidth=.8))
    fig.text(x+.009, .144, f'J{i+1}  /  ID{params["motor_ids"][i]}', fontsize=10,
             color='#61748c')
    fig.text(x+.009, .107, f'{ticks[i]} tick', fontsize=16, weight='bold')
    fig.text(x+.009, .079, f'q = {degrees[i]:+.2f}°', fontsize=10, color=TEAL)
fig.text(.045, .021, f'J4–J6 已按本次姿态对齐。夹爪 ID12 读数为 {ticks[6]} tick，单圈不跨零。',
         fontsize=9, color='#61748c')

output = OUT/'arm6_current_pose_2026-12-17.png'
fig.savefig(output, dpi=180, facecolor=fig.get_facecolor())
plt.close(fig)
print(output)
print(f'Upper arm inclination: {upper_angle:.3f} degrees; forearm: {fore_angle:.3f} degrees')
print(f'Grasp center TCP [mm]: {tcp.tolist()}')
