"""Regression for single-arm commands after near-bound Piper-X feedback."""
from math import radians
from threading import Event, Lock
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from uni_robot_agent.integrations.piper_x.body.core.contract import DeviceError, ErrorCode
from uni_robot_agent.integrations.piper_x.environment.adapter import Adapter
from uni_robot_agent.integrations.piper_x.hardware.planning import RobotGeometry, check_hold_reference
from uni_robot_agent.integrations.piper_x.hardware.transport import SdkWriter
from uni_robot_agent.services.environment.contracts import ArmCommand, JointTarget, PoseCommand, RequestRejected


@pytest.mark.parametrize(("profile", "joint", "angle", "admitted"), [
    ("command_limits", 1, -.02, True),
    ("command_limits", 1, -.021, False),
    ("command_limits", 2, -radians(3), True),
    ("command_limits", 2, -radians(3.01), False),
    ("command_limits", 3, .021, True),
    ("command_limits", 3, radians(3), True),
    ("command_limits", 3, radians(3.01), False),
    ("command_limits", 4, -.021, False),
    ("command_limits", 5, -.021, False),
    ("command_limits", 6, -.021, False),
    ("collision", 3, .01127, False),
])
def test_single_arm_move_admits_only_the_native_hold_envelope(profile, joint, angle, admitted):
    adapter = Adapter.__new__(Adapter)
    limits = SimpleNamespace(joint_names=[f"joint{i}" for i in range(1, 7)],
                             joint_lower=[0., 0., -2.96, 0., 0., 0.], joint_upper=[1., 1., 0., 1., 1., 1.])
    adapter.config = SimpleNamespace(arms={"left": limits, "right": limits}, motion_validation=profile)
    hold = [0.] * 6
    hold[joint - 1] = angle
    target = ArmCommand(pose={"position": [.3, 0., .2], "quaternion": [0., 0., 0., 1.]}, gripper=.5)
    command = PoseCommand(arms={"left": target, "right": JointTarget(joints=hold, gripper=.5)})
    if admitted:
        adapter.validate_commands([command], "direct")
    else:
        with pytest.raises(RequestRejected, match=rf"right joint{joint}.*outside"):
            adapter.validate_commands([command], "direct")


def test_body_expanded_tolerance_is_limited_to_measured_j2_j3_in_command_limits():
    geometry = RobotGeometry.__new__(RobotGeometry)
    bounds = SimpleNamespace(joint_lower=[0., 0., -2.96, 0., 0., 0.], joint_upper=[1., 1., 0., 1., 1., 1.])
    geometry.installation = SimpleNamespace(calibration=SimpleNamespace(arms={"left": bounds}))
    geometry.collision_enabled = False
    position = [0., -radians(3), radians(3), 0., 0., 0.]
    geometry.check({"left": position}, measured=True)
    with pytest.raises(DeviceError, match="Joint range exceeded"):
        geometry.check({"left": position})
    for index, angle in [(0, -.021), (1, -radians(3.01)), (2, radians(3.01)), (3, -.021)]:
        rejected = position.copy()
        rejected[index] = angle
        with pytest.raises(DeviceError, match="Joint range exceeded"):
            geometry.check({"left": rejected}, measured=True)
    geometry.collision_enabled = True
    with pytest.raises(DeviceError, match="Joint range exceeded"):
        geometry.check({"left": position}, measured=True)


def test_body_rejects_a_hold_reference_that_does_not_match_feedback():
    measured = [.01, -.00080, .01127, 0., 0., 0.]
    check_hold_reference("left", measured, measured, .1)
    with pytest.raises(DeviceError, match="held joints differ") as caught:
        check_hold_reference("left", [.5, 0., 0., 0., 0., 0.], measured, .1)
    assert caught.value.stage == "preflight"
    assert caught.value.execution_outcome == "none"


@pytest.mark.parametrize("reference", [None, [0.] * 5, ["0"] * 6, [float("nan")] * 6, [0., [0., 0.]]])
def test_invalid_hold_reference_has_known_no_execution(reference):
    with pytest.raises(DeviceError, match="finite number per joint") as caught:
        check_hold_reference("left", reference, [0.] * 6, .1)
    assert caught.value.code == ErrorCode.INVALID_ARGUMENTS
    assert caught.value.stage == "preflight"
    assert caught.value.execution_outcome == "none"


def test_home_checks_connection_from_raw_feedback_to_legal_command_curve():
    bounds = SimpleNamespace(
        joint_lower=[-1., 0., -1., -1., -1., -1.], joint_upper=[1., 1., 0., 1., 1., 1.],
        home_feedback_tolerances_rad=[0., radians(3), radians(3), 0., 0., 0.],
        motion_limits=SimpleNamespace(joint_step_rad=.06, eef_step_m=.06, eef_rotation_step_rad=.1),
    )
    geometry = RobotGeometry.__new__(RobotGeometry)
    geometry.installation = SimpleNamespace(calibration=SimpleNamespace(arms={"left": bounds, "right": bounds}))
    geometry.collision_enabled = False
    geometry.fk = lambda name, joints: np.eye(4)
    raw = np.array([.2, -radians(3), radians(3), 0., 0., 0.])
    measured = {"left": raw, "right": np.zeros(6)}
    targets = {name: {"target_joints_rad": [0.] * 6} for name in measured}
    path = geometry.plan_home(measured, targets, checkpoint=lambda: None)
    np.testing.assert_allclose(path[0]["left"], [.2, 0., 0., 0., 0., 0.])
    np.testing.assert_allclose(path[-1]["left"], np.zeros(6))
    np.testing.assert_allclose(raw, [.2, -radians(3), radians(3), 0., 0., 0.])

    bounds.motion_limits.joint_step_rad = .05
    with pytest.raises(DeviceError, match="Home entry exceeds command step limits"):
        geometry.plan_home(measured, targets, checkpoint=lambda: None)
    raw[2] = radians(3.01)
    with pytest.raises(DeviceError, match="left J3 home feedback"):
        geometry.plan_home(measured, targets, checkpoint=lambda: None)


@pytest.mark.parametrize("joint", [2, 3])
@pytest.mark.parametrize("side", [-1, 1])
def test_home_feedback_allows_commissioned_tolerance_at_either_bound(joint, side):
    tolerances = [0.] * 6
    tolerances[joint] = radians(3)
    bounds = SimpleNamespace(
        joint_lower=[-1.] * 6, joint_upper=[1.] * 6,
        home_feedback_tolerances_rad=tolerances,
        motion_limits=SimpleNamespace(joint_step_rad=.07, eef_step_m=.06, eef_rotation_step_rad=.1),
    )
    geometry = RobotGeometry.__new__(RobotGeometry)
    geometry.installation = SimpleNamespace(calibration=SimpleNamespace(arms={"left": bounds}))
    geometry.collision_enabled = False
    geometry.fk = lambda name, joints: np.eye(4)
    raw = np.zeros(6)
    raw[joint] = side * (1. + radians(3))
    measured = {"left": raw}
    targets = {"left": {"target_joints_rad": [0.] * 6}}

    path = geometry.plan_home(measured, targets, checkpoint=lambda: None)
    assert path[0]["left"][joint] == side
    assert all(np.all(np.abs(row["left"]) <= 1.) for row in path)
    geometry.check(measured, measured=True, home=True)
    assert geometry.check_measured_segment(measured, path[0], home=True)
    with pytest.raises(DeviceError, match="Joint range exceeded"):
        geometry.check(measured, home=True)
    if joint == 3:
        with pytest.raises(DeviceError, match="Joint range exceeded"):
            geometry.check_measured_segment(measured, path[0])

    raw[joint] = side * (1. + radians(3.001))
    with pytest.raises(DeviceError, match=f"left J{joint + 1} home feedback"):
        geometry.plan_home(measured, targets, checkpoint=lambda: None)
    with pytest.raises(DeviceError, match="Joint range exceeded"):
        geometry.check(measured, measured=True, home=True)


@pytest.mark.parametrize(("overrun_deg", "fault", "enabled", "admitted"), [
    (3., False, True, True),
    (3.01, False, True, False),
    (3., True, True, False),
    (3., False, False, False),
    (3., False, None, False),
])
def test_recovery_requires_healthy_motors_even_near_joint_bounds(overrun_deg, fault, enabled, admitted):
    writer = SdkWriter.__new__(SdkWriter)
    writer._allow_boundary_feedback = True
    writer._write_lock, writer._stopped = Lock(), Event()
    writer._stopped.set()
    writer.calibration = SimpleNamespace(
        joint_lower=[-1., 0., -1., -1., -1., -1.], joint_upper=[1., 1., 0., 1., 1., 1.],
    )
    writer.arm = Mock()
    writer.arm.has_comm_error.return_value = False
    data = dict(joints_rad=[0., -radians(overrun_deg), radians(overrun_deg), 0., 0., 0.],
                fault=fault, motors_enabled=enabled, can_control=True, joint_mode=True, moving=False)
    if admitted:
        writer.resume(lambda: data)
    else:
        with pytest.raises(RuntimeError, match="stationary fault-free joint control"):
            writer.resume(lambda: data)
    assert writer._stopped.is_set() is not admitted
    writer.arm.move_j.assert_not_called()


@pytest.mark.parametrize(("measured", "limited"), [
    ([0., .1, -.2, 0., 0., 0.], [0., .1, -.2, 0., 0., 0.]),
    ([0., .03201, .01179843, .08582, 0., 0.], [0., .03201, 0., .08582, 0., 0.]),
    ([0., -.01, -1.02, 0., 0., 0.], [0., 0., -1., 0., 0., 0.]),
])
def test_stop_uses_sdk_joint_limits_for_measured_hold(measured, limited):
    writer = SdkWriter.__new__(SdkWriter)
    writer._allow_boundary_feedback = True
    writer._write_lock, writer._stopped = Lock(), Event()
    writer.calibration = SimpleNamespace(
        joint_lower=[-1., 0., -1., -1., -1., -1.], joint_upper=[1., 1., 0., 1., 1., 1.],
        motion_limits=SimpleNamespace(joint_step_rad=.1),
    )
    writer.arm = Mock()
    writer.arm.has_comm_error.return_value = False
    timing = {"received_monotonic_ns": "100"}
    data = dict(joints_rad=measured, fault=False, motors_enabled=True,
                can_control=True, joint_mode=True, timing=timing)

    receipt = writer.stop(lambda: data)

    writer.arm.move_j.assert_called_once_with(limited)
    assert writer._stopped.is_set()
    assert receipt["measured_joints_rad"] == measured
    assert receipt["joint_target_rad"] == limited
    assert receipt["hold_command_sent"] and receipt["feedback_timing"] == timing
    assert receipt["physical_stop_guaranteed"] is False


@pytest.mark.parametrize(("measured_j2", "command_limits", "joint_step"), [
    (-.4, True, .5),
    (-.01, False, .1),
    (-.02, True, .01),
])
def test_stop_keeps_admission_closed_for_excessive_hold_correction(measured_j2, command_limits, joint_step):
    writer = SdkWriter.__new__(SdkWriter)
    writer._allow_boundary_feedback = command_limits
    writer._write_lock, writer._stopped = Lock(), Event()
    writer.calibration = SimpleNamespace(
        joint_lower=[-1., 0., -1., -1., -1., -1.], joint_upper=[1.] * 6,
        motion_limits=SimpleNamespace(joint_step_rad=joint_step),
    )
    writer.arm = Mock()
    data = dict(joints_rad=[0., measured_j2, 0., 0., 0., 0.], fault=False, motors_enabled=True,
                can_control=True, joint_mode=True)

    with pytest.raises(RuntimeError, match="allowed correction"):
        writer.stop(lambda: data)

    assert writer._stopped.is_set()
    writer.arm.move_j.assert_not_called()


@pytest.mark.parametrize("measured", [[0.] * 5, [float("nan")] * 6])
def test_stop_rejects_invalid_measured_joints_without_writing(measured):
    writer = SdkWriter.__new__(SdkWriter)
    writer._write_lock, writer._stopped = Lock(), Event()
    writer.arm = Mock()
    data = dict(joints_rad=measured, fault=False, motors_enabled=True,
                can_control=True, joint_mode=True)

    with pytest.raises(RuntimeError, match="six finite measured joints"):
        writer.stop(lambda: data)

    assert writer._stopped.is_set()
    writer.arm.move_j.assert_not_called()
