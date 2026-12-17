"""Shared hardware defaults in the measured arm6_calibrated base frame."""

import math
from pathlib import Path

import yaml

# Shared client limits. These do not set gripper speed or endpoint tolerance.
TCP_SPEED_LIMIT_M_S = 0.025
JOINT_JOG_SPEED_RAD_S = 0.04

DEFAULTS = {
    'device': '/dev/ttyUSB0',
    'baud_rate': 1000000,
    'base_frame': 'arm6_calibrated',
    'calibration_confirmed': True,
    'geometry_confirmed': True,
    # User-taught encoder pose, independent of model zero_ticks. Gripper is held.
    'home_on_enable': False,
    'home_confirmed': True,
    'home_ticks': [3449, 1227, 1416, 2141, 1813, 2038],
    'home_arrival_tolerance_rad': math.radians(3.0),
    'calibration_jog_step_ticks': 20,
    'gamepad_speed_scale': 3.0,
    'gamepad_joint_speed_ratio': 0.4,
    'gamepad_cartesian_speed_m_s': 0.02,
    'gamepad_command_timeout_s': 0.25,
    # J1..J6 then gripper; the gripper ID is confirmed by the user.
    'motor_ids': [1, 2, 3, 5, 4, 11, 12],
    'expected_model_numbers': [1120, 1120, 1120, 1000, 1000, 1000, 1000],
    # Measured A0 mapping, including the confirmed 2026-12-17 wrist reassembly.
    'zero_ticks': [1971, 977, 2035, 2069, 2017, 2038],
    'joint_directions': [1, 1, -1, 1, -1, 1],
    # J1/J2 retain legacy bounds; ID3 lower bound is the measured holding pose.
    # Reassembly 2026-12-02: ID4 is bounded to measured 880..3200 ticks.
    # ID5/ID11: bounded 0..4095; endpoints never wrap into another turn.
    'position_min_ticks': [0, 740, 1039, 0, 880, 0],
    'position_max_ticks': [4095, 2700, 3347, 4095, 3200, 4095],
    # CRAIG MODIFIED DH: Rx(alpha_prev) Tx(a_prev) Rz(q + offset) Tz(d).
    # CAD link geometry with measured A0 reference angles in arm6_calibrated.
    # Per row i: a[i-1], alpha[i-1], d[i], theta_offset[i].
    'dh_a_m': [0.0, 0.0, 0.2489377, 0.0000077, 0.0, 0.0],
    'dh_d_m': [0.0495, 0.0, -0.011977, 0.2905981, 0.0, 0.0735],
    'dh_alpha_rad': [0.0, math.pi / 2, 0.0, math.pi / 2, math.pi / 2, -math.pi / 2],
    'dh_offsets_rad': [0.0, math.radians(-5.0), math.radians(181.0),
                       math.pi, 0.0, 0.0],
    # Frame 6 is the gripper adapter CAD origin; d6 already includes 73.5 mm.
    # User-supplied SolidWorks grasp center, expressed in local frame 6.
    # Midpoint of the centers of the two flat inner finger gripping surfaces.
    'tcp_xyz_m': [0.002330, -0.012790, 0.120000],
    'tcp_rpy_rad': [0.0, 0.0, 0.0],
    # ID12 measured 2026-12-17: opens from 1991 to 711 in single-turn Mode 3.
    'gripper_closed_ticks': 1991,
    'gripper_open_ticks': 711,
    'gripper_wraps_zero': False,
    'gripper_max_width_m': 0.06,
    'gripper_speed_m_s': 0.01,
    'gripper_goal_pwm_limit': 132,  # About 15% duty, not a calibrated grip force.
    'gripper_contact_preload_ticks': 5,
    'joint_velocity_limits_rad_s': [0.10, 0.10, 0.10, 0.50, 0.50, 0.50],
    'joint_acceleration_limits_rad_s2': [0.04, 0.04, 0.04, 0.20, 0.20, 0.20],
    'gripper_acceleration_m_s2': 0.02,
    'profile_acceleration': 5,
    'profile_velocity': 12,
    'rate_hz': 30.0,
    'feedback_timeout_s': 0.25,
    'max_tracking_error_rad': 0.12,
    'gripper_tracking_error_m': 0.006,
    'arrival_tolerance_rad': 0.008,
    'gripper_arrival_tolerance_m': 0.001,
    'settle_time_s': 0.2,
    'arrival_timeout_s': 5.0,
    'cartesian_resolution_m': 0.001,
    'cartesian_resolution_rad': 0.05,
    'max_ik_joint_step_rad': 0.25,
    'max_trajectory_duration_s': 300.0,
    'max_waypoints': 2000,
}

# Old trial YAMLs may still contain these settings. Continuous control never
# used them, so ignore only these names while rejecting other unknown keys.
RETIRED_GAMEPAD_PARAMETERS = frozenset((
    'gamepad_cartesian_step_m', 'gamepad_jog_step_ticks', 'gamepad_settle_time_s',
))

def load_parameters(path):
    """Load wildcard and named ROS 2 sections, rejecting unknown options."""
    content = yaml.safe_load(Path(path).read_text(encoding='utf-8')) or {}
    result = dict(DEFAULTS)
    found = False
    for name in ('/**', 'arm6', '/arm6'):
        if name in content:
            result.update({key: value for key, value in content[name].get('ros__parameters', {}).items()
                           if key not in RETIRED_GAMEPAD_PARAMETERS})
            found = True
    if not found:
        raise ValueError('Expected ROS 2 YAML section /**, arm6 or /arm6')
    unknown = set(result)-set(DEFAULTS)
    if unknown:
        raise ValueError(f'Unknown arm6 parameters: {sorted(unknown)}')
    return result
