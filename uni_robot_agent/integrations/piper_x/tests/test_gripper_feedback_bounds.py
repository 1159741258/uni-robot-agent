"""Check a coordinated path against the real SDK writer's command bounds."""

import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from uni_robot_agent.integrations.piper_x.body.core.arm.tracking import TrackingLimits
from uni_robot_agent.integrations.piper_x.body.core.contract import DeviceError, ErrorCode
from uni_robot_agent.integrations.piper_x.hardware import arms
from uni_robot_agent.integrations.piper_x.hardware.transport import SdkWriter


@pytest.mark.parametrize(("left_feedback_m", "left_target"), [
    (-.001, 0.),
    (.101, 1.),
    (-.001001, 0.),
])
def test_group_path_normalizes_gripper_feedback_before_dispatch(monkeypatch, left_feedback_m, left_target):
    names = ("left", "right")
    joints = {name: np.zeros(6) for name in names}
    calibration = SimpleNamespace(
        gripper_closed_m=0., gripper_open_m=.1, gripper_effort=2.,
        joint_lower=[-1.] * 6, joint_upper=[1.] * 6, rotation_radius_m=.15,
        T_flange_from_grasp=np.eye(4), motion_limits=SimpleNamespace(gripper_speed_fraction_s=2.),
    )
    widths = {"left": left_feedback_m, "right": 0.}

    def feedback(name):
        return {
            "joints_rad": joints[name], "agx_gripper": {"width_m": widths[name]},
            "timing": {"received_monotonic_ns": str(time.monotonic_ns())}, "moving": False,
        }

    body = arms.ArmBody.__new__(arms.ArmBody)
    body.execute = True
    body._by_device = {name: name for name in names}
    body.robot = SimpleNamespace(
        arms={name: SimpleNamespace(device_id=name) for name in names}, robot_id="test",
        control_frequency_hz=12., trajectory_frequency_hz=None, stop_timeout_s=.2,
        motion_validation="command_limits", feedback_max_age_s=.1,
    )
    body.installation = SimpleNamespace(calibration=SimpleNamespace(arms=dict.fromkeys(names, calibration)))
    body.tracking_limits = TrackingLimits(settle_duration_s=.01)
    body._blocked = threading.Event()
    body._planning_lock = threading.Lock()
    body._dispatch_lock = threading.Lock()
    body._hold_references = {}
    body._writers = {}
    body._stop_all = Mock(return_value={})
    body._require_feedback = lambda name, **_: feedback(name)
    body._hold_monitors = Mock(return_value={})
    body._hold_reports = Mock(return_value={})
    body._measured_flange = Mock(return_value=np.eye(4))
    body._tracking_pose = body._tracking_target = Mock(return_value=[0.] * 6)
    body._arrival_error = Mock(return_value=(True, {}))
    body.geometry = Mock()
    body.geometry.entry_recovery.return_value = None
    body.geometry.fk.return_value = np.eye(4)
    body.geometry.plan.return_value = [joints, joints]
    body.geometry.check_measured_segment.return_value = True
    monkeypatch.setattr(arms, "JointTrajectory", lambda *_args, **_kwargs: SimpleNamespace(
        duration=.5, knots=(0., 1.), at=lambda _fraction: joints, timing={},
    ))
    for name in names:
        writer = SdkWriter.__new__(SdkWriter)
        writer.calibration = calibration
        writer._write_lock = threading.Lock()
        writer._stopped = threading.Event()
        writer.arm = Mock()
        writer.arm.has_comm_error.return_value = False
        writer.gripper = Mock()
        body._writers[name] = writer

    params = {"targets": {
        "left": {"hold_joints": [0.] * 6, "gripper_opening": left_target},
        "right": {"target_frame": "right/base", "target_position_m": [0.] * 3,
                  "target_rpy_rad": [0.] * 3, "gripper_opening": 1.},
    }, "max_segments": 8, "segment_m": .04, "max_duration_s": 4.}
    cancel = threading.Event()
    if left_feedback_m < -.001:
        with pytest.raises(DeviceError) as caught:
            body.invoke(names, "move_eef_group", params, cancel=cancel, progress=Mock())
        assert caught.value.code == ErrorCode.OBSERVATION_STALE
        assert caught.value.stage == "preflight"
        assert caught.value.execution_outcome == "none"
        for writer in body._writers.values():
            writer.arm.move_j.assert_not_called()
    else:
        result = body.invoke(names, "move_eef_group", params, cancel=cancel, progress=Mock())
        assert result["requested_targets_reached"]
        assert result["command_ticks"] == 6
        left_writes = body._writers["left"].gripper.move_gripper_m.call_args_list
        right_writes = body._writers["right"].gripper.move_gripper_m.call_args_list
        assert [call.kwargs["value"] for call in left_writes] == [left_target * .1] * 6
        assert right_writes[0].kwargs["value"] == pytest.approx(.1 / 6)
        assert right_writes[-1].kwargs["value"] == pytest.approx(.1)
    body._stop_all.assert_not_called()
