"""Numerical checks independent of ROS or physical motors."""

from pathlib import Path
import math

import numpy as np
import pytest
import yaml

from arm6_ros2.config import DEFAULTS, load_parameters
from arm6_ros2.model import (ArmModel, pose_matrix, quaternion_from_matrix,
                            rotation_exp, rotation_vector)
from arm6_ros2.trajectory import Plan

REFERENCE_TICKS = [3923, 1061, 2105, 2048, 2300, 2048, 1351]

# Frozen CAD reference used only by the geometry conversion regression tests.
CAD_REFERENCE = {
    'zero_ticks': [3819, 989, 2013, 4093, 2572, 3610],
    'joint_directions': [1, -1, -1, 1, 1, 1],
    'dh_offsets_rad': [math.radians(87.4126), math.radians(60.5269),
                       math.radians(11.5950), -math.pi/2, 0.0, 0.0],
    'tcp_xyz_m': [0.0, 0.0, 0.0],
    'tcp_rpy_rad': [0.0, 0.0, 0.0],
}


def test_encoder_calibration_and_measured_motion_limits():
    assert DEFAULTS['base_frame'] == 'arm6_calibrated'
    assert DEFAULTS['zero_ticks'] == [1971, 977, 2035, 2069, 2017, 2038]
    assert DEFAULTS['joint_directions'] == [1, 1, -1, 1, -1, 1]
    assert DEFAULTS['position_min_ticks'][:3] == [0, 740, 1039]
    assert DEFAULTS['position_max_ticks'][:3] == [4095, 2700, 3347]
    assert DEFAULTS['motor_ids'][:3] == [1, 2, 3]
    assert DEFAULTS['joint_velocity_limits_rad_s'] == [0.1]*3 + [0.5]*3
    assert DEFAULTS['gripper_closed_ticks'] == 1991
    assert DEFAULTS['gripper_open_ticks'] == 711
    assert DEFAULTS['gripper_wraps_zero'] is False
    assert DEFAULTS['calibration_confirmed'] is True
    assert DEFAULTS['geometry_confirmed'] is True
    assert DEFAULTS['home_on_enable'] is False


def test_cad_saved_pose_matches_assembly_adapter_origin():
    model = ArmModel(CAD_REFERENCE)
    # Independent assembly reference, in mm; allow 1 micrometre for rounded DH rows.
    assert np.allclose(model.forward(np.zeros(6))[:3, 3] * 1000,
                       [9.2073, 469.0624, 154.4533], atol=0.001, rtol=0)
    assert np.allclose(model.tcp, np.eye(4))


def test_cad_spherical_wrist_axes_and_adapter_distance():
    model = ArmModel()
    saved = model.chain(np.zeros(6))
    assert np.allclose(saved[4][:3, 2], saved[6][:3, 2], atol=1e-12)
    random = np.random.default_rng(34)
    for _ in range(100):
        chain = model.chain(random.uniform(model.lower, model.upper))
        wrist = chain[4][:3, 3]
        for index in (4, 5, 6):
            # All three wrist axis lines pass through the same point.
            assert np.linalg.norm(np.cross(wrist-chain[index][:3, 3],
                                           chain[index][:3, 2])) < 1e-12
        assert np.allclose(chain[6][:3, 3]-wrist, 0.0735*chain[6][:3, 2], atol=1e-12)


def test_grasp_center_is_in_local_frame_six_without_repeating_wrist_offset():
    model = ArmModel()
    grasp_local = np.array([0.002330, -0.012790, 0.120000])
    assert np.array_equal(model.tcp[:3, 3], grasp_local)
    assert np.array_equal(model.tcp[:3, :3], np.eye(3))
    random = np.random.default_rng(120)
    for joints in random.uniform(model.lower, model.upper, (20, 6)):
        chain = model.chain(joints)
        frame6, wrist = chain[6], chain[4][:3, 3]
        tcp = model.forward(joints)
        assert np.allclose(tcp[:3, 3], frame6[:3, 3] + frame6[:3, :3] @ grasp_local,
                           atol=1e-12)
        assert np.allclose(frame6[:3, :3].T @ (tcp[:3, 3]-wrist),
                           [0.002330, -0.012790, 0.193500], atol=1e-12)
        assert np.allclose(tcp[:3, :3], frame6[:3, :3], atol=1e-12)


@pytest.mark.parametrize('tool', [{}, {'tcp_xyz_m': [0.01, -0.02, 0.08],
                                     'tcp_rpy_rad': [0.2, -0.1, 0.3]}])
def test_modified_dh_matches_original_standard_cad_model(tool):
    model = ArmModel({**CAD_REFERENCE, **tool})
    # Frozen original CAD standard-DH rows, independent of the new MDH defaults.
    rows = [
        (0, 0.0495, 90, 87.4126),
        (0.2489377, 0, 0, 60.5269),
        (0.0000077, -0.011977, 90, 11.5950),
        (0, 0.2905981, 90, -90),
        (0, 0, -90, 0),
        (0, 0.0735, 0, 0),
    ]
    random = np.random.default_rng(62)
    for joints in [np.zeros(6), model.lower, model.upper,
                   *random.uniform(model.lower, model.upper, (100, 6))]:
        reference = np.eye(4)
        for q, (a, d, alpha_deg, offset_deg) in zip(joints, rows):
            theta, alpha = q + math.radians(offset_deg), math.radians(alpha_deg)
            c, s, ca, sa = math.cos(theta), math.sin(theta), math.cos(alpha), math.sin(alpha)
            standard = np.array([[c, -s*ca, s*sa, a*c], [s, c*ca, -c*sa, a*s],
                                 [0, sa, ca, d], [0, 0, 0, 1]])
            reference = reference @ standard
        # Original a6=alpha6=0, so both frame 6 definitions coincide.
        assert np.allclose(model.forward(joints), reference @ model.tcp, atol=1e-12, rtol=0)


@pytest.mark.parametrize('filename', ['arm6.yaml', 'arm6_calibration.yaml'])
def test_yaml_matches_defaults(filename):
    path = Path(__file__).resolve().parents[1]/'config'/filename
    assert yaml.safe_load(path.read_text())['/**']['ros__parameters'] == DEFAULTS


def test_reassembled_a0_mapping_preserves_geometry_and_taught_home():
    path = Path(__file__).resolve().parents[1]/'config/arm6_calibration.yaml'
    parameters = load_parameters(path)
    before = ArmModel({**parameters, 'zero_ticks': [1971, 977, 2035, 1045, 1502, 3610]})
    after = ArmModel(parameters)
    assert parameters['zero_ticks'] == [1971, 977, 2035, 2069, 2017, 2038]
    old_pose = [1971, 977, 2035, 1045, 1502, 3610, 1351]
    new_pose = [1971, 977, 2035, 2069, 2017, 2038, 1351]
    old_home = [3449, 1227, 1416, 1117, 1298, 3610, 1351]
    new_home = parameters['home_ticks']+[1351]
    assert new_home[:6] == [3449, 1227, 1416, 2141, 1813, 2038]
    for old, new in ((old_pose, new_pose), (old_home, new_home)):
        assert np.allclose(before.decode(old), after.decode(new), atol=1e-12)
        assert np.allclose(before.forward(before.decode(old)[:6]),
                           after.forward(after.decode(new)[:6]), atol=1e-12)
        assert after.encode(after.decode(new)) == tuple(new)


def test_configuration_sections_and_obsolete_options(tmp_path):
    path = tmp_path/'arm6.yaml'
    path.write_text(yaml.safe_dump({
        '/**': {'ros__parameters': {'baud_rate': 57600, 'gamepad_cartesian_step_m': 0.001,
                                    'gamepad_jog_step_ticks': 20, 'gamepad_settle_time_s': 0.05}},
        'arm6': {'ros__parameters': {'baud_rate': 1000000}},
        '/arm6': {'ros__parameters': {'device': '/test/only'}},
    }))
    parameters = load_parameters(path)
    assert parameters.keys() == DEFAULTS.keys()
    assert parameters['baud_rate'] == 1000000
    assert parameters['device'] == '/test/only'
    path.write_text('/**:\n  ros__parameters:\n    dry_run: true\n')
    with pytest.raises(ValueError, match='Unknown arm6 parameters'):
        load_parameters(path)
    path.write_text('unrelated: {}\n')
    with pytest.raises(ValueError, match='Expected ROS 2 YAML'):
        load_parameters(path)


def test_encoding_roundtrip_and_reversed_gripper():
    for parameters in ({}, {'gripper_wraps_zero': True, 'gripper_open_ticks': 3180, 'gripper_closed_ticks': 280},
                       {'gripper_wraps_zero': False, 'gripper_closed_ticks': 350, 'gripper_open_ticks': 3150},
                       {'gripper_wraps_zero': False, 'gripper_closed_ticks': 3150, 'gripper_open_ticks': 350}):
        model = ArmModel(parameters)
        reference = REFERENCE_TICKS.copy()
        reference[6] = sum(model.gripper_limits) // 2
        for raw in ((0, 740, 1039, 0, 880, 0, model.gripper_limits[0]),
                    (4095, 2700, 3347, 4095, 3200, 4095, model.gripper_limits[1]), reference):
            assert model.encode(model.decode(raw)) == tuple(raw)
        assert model.encode(np.r_[np.zeros(6), 0])[6] == model.closed
        assert model.encode(np.r_[np.zeros(6), model.width])[6] == model.opened
        midpoint = REFERENCE_TICKS.copy()
        midpoint[6] = sum(model.gripper_limits) // 2
        assert model.decode(midpoint)[6] == pytest.approx(model.width / 2)
        for outside_tick in (model.gripper_limits[0]-1, model.gripper_limits[1]+1):
            raw = REFERENCE_TICKS.copy()
            raw[6] = outside_tick
            with pytest.raises(ValueError, match='outside calibrated motion limits'):
                model.encode(model.decode(raw))
        for state in (np.r_[np.zeros(6), -0.001], np.zeros(6), np.full(7, np.nan)):
            with pytest.raises(ValueError):
                model.encode(state)


def test_gripper_zero_crossing_is_one_continuous_bounded_arc():
    model = ArmModel({'gripper_closed_ticks': 3080, 'gripper_open_ticks': 200, 'gripper_wraps_zero': True})
    raw = REFERENCE_TICKS.copy()
    raw[6] = 3080
    closed = model.decode(raw)
    raw[6] = 200
    opened = model.decode(raw)
    assert closed[6] == 0
    assert opened[6] == pytest.approx(model.width)
    plan = Plan(model, closed, [opened])
    ticks = np.array([model.encode(plan.sample(t))[6]
                      for t in np.linspace(0, plan.duration, 301)])
    assert ticks[0] == 3080 and ticks[-1] == 4296
    assert ticks[-1]-ticks[0] == 1216
    assert np.all(np.diff(ticks) >= 0)
    assert np.any(ticks < 4096) and np.any(ticks >= 4096)
    for outside in (201, 2000, 3079, 4297, 4296+4096):
        raw[6] = outside
        with pytest.raises(ValueError, match='outside calibrated motion limits'):
            model.encode(model.decode(raw))


def test_reassembled_id4_measured_bounds_and_id11_zero():
    model = ArmModel()
    assert model.zero[5] == DEFAULTS['home_ticks'][5] == 2038
    for tick in (880, 3200):
        raw = REFERENCE_TICKS.copy()
        raw[4] = tick
        state = model.decode(raw)
        assert model.encode(state) == tuple(raw)
    for tick in (879, 3201):
        raw = REFERENCE_TICKS.copy()
        raw[4] = tick
        with pytest.raises(ValueError, match='outside calibrated motion limits'):
            model.encode(model.decode(raw))
    raw = REFERENCE_TICKS.copy()
    raw[5] = 2038
    assert model.decode(raw)[5] == 0


@pytest.mark.parametrize('start_tick,end_tick', [(4095, 0), (0, 4095)])
@pytest.mark.parametrize('index', [3, 5])
def test_id5_and_id11_traverse_single_turn_interval_without_wrapping(start_tick, end_tick, index):
    model = ArmModel()
    start_raw = REFERENCE_TICKS.copy()
    end_raw = REFERENCE_TICKS.copy()
    start_raw[index], end_raw[index] = start_tick, end_tick
    start, end = model.decode(start_raw), model.decode(end_raw)
    plan = Plan(model, start, [end])
    ticks = np.array([model.encode(plan.sample(t))[index]
                      for t in np.linspace(0, plan.duration, 201)])
    assert ticks[0] == start_tick and ticks[-1] == end_tick
    assert 2047 <= ticks[100] <= 2048
    assert np.all((0 <= ticks) & (ticks <= 4095))
    assert np.all(np.diff(ticks) * np.sign(end_tick-start_tick) >= 0)
    for outside_tick in (-1, 4096):
        outside = start_raw.copy()
        outside[index] = outside_tick
        with pytest.raises(ValueError, match='outside calibrated motion limits'):
            Plan(model, start, [model.decode(outside)])
    for turns in (-1, 1, 2):
        target = start.copy()
        target[index] += turns * 2 * math.pi
        with pytest.raises(ValueError, match='outside calibrated motion limits'):
            Plan(model, start, [target])


@pytest.mark.parametrize('settings', [
    {'motor_ids': [1, 2, 3, 4, 5, 6, 6]}, {'expected_model_numbers': [1120]*6+[999]},
    {'dh_a_m': [0]*5}, {'dh_offsets_rad': [0, 0, 0, 0, 0, float('nan')]},
    {'joint_directions': [1, 1, 1, 1, 1, 0]}, {'position_min_ticks': [0]*5+[4096]},
    {'gripper_open_ticks': 1991}, {'gripper_speed_m_s': float('nan')},
])
def test_invalid_configuration(settings):
    with pytest.raises(ValueError):
        ArmModel(settings)


def test_jacobian_matches_numerical_pose_derivative():
    model = ArmModel({'tcp_xyz_m': [0.01, -0.02, 0.12], 'tcp_rpy_rad': [0.2, -0.1, 0.3]})
    q = model.decode(REFERENCE_TICKS)[:6]
    current = model.forward(q)
    numeric = np.zeros((6, 6))
    for i in range(6):
        moved = q.copy()
        moved[i] += 1e-7
        pose = model.forward(moved)
        numeric[:, i] = np.r_[(pose[:3, 3]-current[:3, 3])/1e-7,
                               rotation_vector(pose[:3, :3] @ current[:3, :3].T)/1e-7]
    assert np.allclose(numeric, model.jacobian(q), atol=2e-7)


def test_ik_roundtrip_nearby_and_unreachable_pose():
    model = ArmModel()
    seed = model.decode(REFERENCE_TICKS)[:6]
    random = np.random.default_rng(21)
    for _ in range(35):
        target_q = seed+random.uniform(-0.05, 0.05, 6)
        target = model.forward(target_q)
        result = model.inverse(target, seed)
        actual = model.forward(result)
        assert np.linalg.norm(actual[:3, 3]-target[:3, 3]) < 1e-5
        assert np.linalg.norm(rotation_vector(actual[:3, :3] @ target[:3, :3].T)) < 1e-4
    target = np.eye(4)
    target[0, 3] = 5
    with pytest.raises(ValueError, match='IK solution'):
        model.inverse(target, seed)


@pytest.mark.parametrize('angle', [0, 1e-8, 0.3, np.pi-1e-8, np.pi])
def test_quaternion_and_rotation_roundtrip(angle):
    axis = np.array([1, -2, 3])/np.sqrt(14)
    rotation = rotation_exp(angle*axis)
    q = quaternion_from_matrix(rotation)
    assert np.allclose(pose_matrix([1, 2, 3], q)[:3, :3], rotation, atol=1e-7)
    with pytest.raises(ValueError):
        pose_matrix([0, 0, 0], [0, 0, 0, 0])


def test_cartesian_path_position_and_orientation_are_preflighted():
    model = ArmModel()
    start = model.decode(REFERENCE_TICKS)[:6]
    target = model.forward(start+np.array([-0.02, 0.02, -0.01, 0.02, -0.02, 0.01]))
    path = model.cartesian_path(start, target)
    origin = model.forward(start)
    for i, q in enumerate(path, 1):
        pose = model.forward(q)
        expected = origin[:3, 3]+(target[:3, 3]-origin[:3, 3])*i/len(path)
        assert np.linalg.norm(pose[:3, 3]-expected) < 1e-5
    assert np.allclose(model.forward(path[-1]), target, atol=1e-4)


def test_quintic_speed_acceleration_and_bounds():
    model = ArmModel()
    start = model.decode(REFERENCE_TICKS)
    end = start+np.array([-0.05, 0.03, 0.02, 0.1, -0.1, 0.1, 0.01])
    plan = Plan(model, start, [end])
    times = np.linspace(0, plan.duration, 2001)
    samples = np.stack([plan.sample(t) for t in times])
    velocity = np.diff(samples, axis=0)/(times[1]-times[0])
    acceleration = np.diff(velocity, axis=0)/(times[1]-times[0])
    assert np.all(np.max(np.abs(velocity), axis=0) <= model.velocity+1e-7)
    assert np.all(np.max(np.abs(acceleration), axis=0) <= model.acceleration+1e-7)
    assert np.array_equal(plan.sample(-10), start)
    assert np.array_equal(plan.sample(plan.duration+1), end)
    for sample in samples[::50]:
        model.encode(sample)
    for times in ([0], [0.001], [-1], [float('nan')]):
        with pytest.raises(ValueError):
            Plan(model, start, [end], times)

