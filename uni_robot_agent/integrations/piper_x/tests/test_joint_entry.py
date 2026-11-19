"""Regression for single-arm commands after near-bound Piper-X feedback."""
from types import SimpleNamespace

import pytest

from uni_robot_agent.integrations.piper_x.body.core.contract import DeviceError, ErrorCode
from uni_robot_agent.integrations.piper_x.environment.adapter import Adapter
from uni_robot_agent.integrations.piper_x.hardware.planning import check_hold_reference
from uni_robot_agent.services.environment.contracts import ArmCommand, JointTarget, PoseCommand, RequestRejected


@pytest.mark.parametrize(("profile", "hold", "admitted"), [
    ("command_limits", [.01, -.00080, .01127], True),
    ("command_limits", [.00, .00375, .00855], True),
    ("command_limits", [.01, .01, .021], False),
    ("collision", [.01, -.00080, .01127], False),
])
def test_single_arm_move_admits_only_the_native_hold_envelope(profile, hold, admitted):
    adapter = Adapter.__new__(Adapter)
    limits = SimpleNamespace(joint_names=["joint1", "joint2", "joint3"],
                             joint_lower=[-2.61, 0., -2.96], joint_upper=[2.61, 3.14, 0.])
    adapter.config = SimpleNamespace(arms={"left": limits, "right": limits}, motion_validation=profile)
    target = ArmCommand(pose={"position": [.3, 0., .2], "quaternion": [0., 0., 0., 1.]}, gripper=.5)
    command = PoseCommand(arms={"left": target, "right": JointTarget(joints=hold, gripper=.5)})
    if admitted:
        adapter.validate_commands([command], "direct")
    else:
        with pytest.raises(RequestRejected, match=r"right joint[23].*outside"):
            adapter.validate_commands([command], "direct")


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
