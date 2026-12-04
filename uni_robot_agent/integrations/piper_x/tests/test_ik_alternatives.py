"""CPU regressions for bounded IK search and advisory orientation alternatives."""

from copy import deepcopy
from types import SimpleNamespace as NS

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from uni_robot_agent.integrations.piper_x.hardware.planning import RobotGeometry
from uni_robot_agent.integrations.piper_x.environment.adapter import Adapter
from uni_robot_agent.integrations.piper_x.environment.kinematics import from_eef
from uni_robot_agent.integrations.piper_x.body.core.contract import (
    DeviceError,
    ErrorCode,
)


@pytest.fixture
def geometry():
    # A smooth local minimum at q0=0 exercises a genuine failed Jacobian seed.
    g = object.__new__(RobotGeometry)
    calibration = NS(
        joint_lower=[-1.0] * 6,
        joint_upper=[1.0] * 6,
        rotation_radius_m=0.15,
        tracking_tolerance_rad=0.1,
    )
    g.installation = NS(
        calibration=NS(arms={"left": calibration}),
        robot=NS(arms={"left": NS(device_id="arm-a")}),
    )
    g.tracking_limits = NS(hold_admission_joint_rad=0.1)
    g.mesh_checks, g.reach = None, 0.1
    g._subdivisions = lambda a, b: 1
    g._within_command_step = lambda a, b: True

    def fk(name, q):
        return from_eef([q[0] ** 2, q[1], q[2]], q[3:])

    def fk_jacobian(name, q):
        jac = np.eye(6)
        jac[0, 0] = 2 * q[0]
        jac[3:, 3:] = np.column_stack(
            (
                [1.0, 0, 0],
                Rotation.from_euler("x", q[3]).apply([0, 1.0, 0]),
                Rotation.from_euler("xy", q[3:5]).apply([0, 0, 1.0]),
            )
        )
        return fk(name, q), jac

    def check(rows, inflation=None):
        if any(np.any(np.abs(q) > 1 + 1e-12) for q in rows.values()):
            raise DeviceError(ErrorCode.LIMIT_VIOLATION, "Joint range exceeded")

    g.fk, g.fk_jacobian, g.check = fk, fk_jacobian, check
    return g


def test_multistart_recovers_local_minimum_through_normal_path_checks(geometry):
    g = geometry
    goal = from_eef([0.02, 0, 0], [0, 0, 0])
    with pytest.raises(DeviceError, match="IK failed"):
        g.ik("left", goal, np.zeros(6))
    checked = []
    check = g.check
    g.check = lambda row, inflation=None: (checked.append(row), check(row, inflation))[
        -1
    ]
    path = g.plan(
        {"left": np.zeros(6)},
        {"left": {"target_position_m": [0.02, 0, 0], "target_rpy_rad": [0, 0, 0]}},
        segment_m=0.02,
        max_segments=24,
    )
    assert abs(g.fk("left", path[-1]["left"])[0, 3] - 0.02) < 0.002
    assert checked
    assert all(np.max(abs(row["left"])) <= 1 for row in path)
    assert (
        max(np.max(abs(b["left"] - a["left"])) for a, b in zip(path, path[1:])) <= 0.15
    )


def test_unreachable_target_retains_limits_and_reports_bounded_search(geometry):
    goal = from_eef([2, 0, 0], [0, 0, 0])
    report = geometry.goal_check("left", goal, [("measured", np.zeros(6))])
    assert (
        report["status"] == "no_verified_solution" and report["path_checked"] is False
    )
    assert len(report["attempts"]) > 1
    for attempt in report["attempts"]:
        assert np.max(abs(np.array(attempt["candidate_joints_rad"]))) <= 1
    assert report["ik_branches"] == "bounded_multistart_not_exhaustive"


def test_goal_search_deduplicates_identical_seeds(geometry):
    report = geometry.goal_check(
        "left",
        from_eef([2, 0, 0], [0, 0, 0]),
        [("measured", np.zeros(6)), ("last", np.zeros(6))],
    )
    assert [x["seed"] for x in report["attempts"]].count("measured") == 1
    assert "last" not in [x["seed"] for x in report["attempts"]]


def test_alternative_preserves_control_site_not_flange_position(geometry):
    target = from_eef([0.25, 0.1, 0.3], [1.2, 0, 0])
    offset = np.array([0, 0, 0.1425])
    start = np.array([0.5, 0.1, 0.3, 0.5, 0, 0])
    suggestion = geometry.orientation_alternative(
        "left", target, {"left": start}, offset
    )
    assert suggestion["status"] == "verified_endpoint"
    assert (
        suggestion["path_checked"] is False
        and suggestion["requires_new_command"] is True
    )
    actual = from_eef(suggestion["flange_position_m"], suggestion["flange_rpy_rad"])
    np.testing.assert_allclose(
        actual[:3, 3] + actual[:3, :3] @ offset,
        target[:3, 3] + target[:3, :3] @ offset,
        atol=0.002,
    )
    assert np.linalg.norm(actual[:3, 3] - target[:3, 3]) > 0.01
    assert np.max(abs(np.array(suggestion["joints_rad"]))) <= 1
    assert 0 < suggestion["orientation_change_rad"] <= 0.25 + 0.02
    np.testing.assert_array_equal(target, from_eef([0.25, 0.1, 0.3], [1.2, 0, 0]))


def test_colliding_alternative_is_never_advertised(geometry):
    def collision(*args):
        raise DeviceError(
            ErrorCode.LIMIT_VIOLATION, "Self or inter-arm collision clearance failed"
        )

    geometry.check = collision
    suggestion = geometry.orientation_alternative(
        "left",
        from_eef([0.25, 0.1, 0.3], [1.2, 0, 0]),
        {"left": np.array([0.5, 0.1, 0.3, 0.5, 0, 0])},
        [0, 0, 0.1425],
    )
    assert suggestion["status"] == "no_verified_alternative"


@pytest.mark.parametrize("method", ["goal", "alternative", "search"])
def test_cancellation_propagates_in_all_extra_searches(geometry, method):
    def cancelled():
        raise DeviceError(ErrorCode.PRECONDITION_FAILED, "cancelled")

    target = from_eef([2, 0, 0], [0, 0, 0])
    q = np.zeros(6)
    with pytest.raises(DeviceError, match="cancelled"):
        if method == "goal":
            geometry.goal_check("left", target, [("measured", q)], checkpoint=cancelled)
        elif method == "alternative":
            geometry.orientation_alternative(
                "left", target, {"left": q}, [0, 0, 0], checkpoint=cancelled
            )
        else:
            geometry._ik_search(
                "left",
                target,
                q,
                DeviceError(ErrorCode.LIMIT_VIOLATION, "IK", details={}),
                checkpoint=cancelled,
            )


def test_adapter_converts_suggestion_to_world_grasp_site_without_mutating_receipt():
    adapter = object.__new__(Adapter)
    base = from_eef([0.3, -0.6, 0.1], [0.2, 0.3, -0.4])
    tcp = from_eef([0.02, 0, 0.14], [0.1, 0, 0.2])
    adapter.config = NS(
        arms={
            "right": NS(
                device_id="arm-b",
                T_world_from_controller=base,
                T_native_from_grasp=tcp,
                grasp_site="right/grasp",
            )
        }
    )
    native = {
        "status": "verified_endpoint",
        "frame": "arm-b/base",
        "flange_position_m": [0.2, 0.1, 0.3],
        "flange_rpy_rad": [0.3, -0.2, 0.1],
        "control_site_position_error_m": 0.001,
        "orientation_change_rad": 0.2,
        "path_checked": False,
        "requires_new_command": True,
    }
    operation = {
        "device_ids": ["arm-b"],
        "error": {
            "code": "limit_violation",
            "details": {"orientation_alternative": native},
        },
    }
    original = deepcopy(operation)
    result = adapter._planning_error(operation)["details"]["orientation_alternative"]
    assert (
        result["arm"] == "right"
        and result["frame"] == "world"
        and result["control_site"] == "right/grasp"
    )
    actual = from_eef(result["pose"][:3], result["pose"][3:])
    np.testing.assert_allclose(
        actual,
        base @ from_eef(native["flange_position_m"], native["flange_rpy_rad"]) @ tcp,
        atol=1e-12,
    )
    assert operation == original
    assert result["path_checked"] is False and result["requires_new_command"] is True


def test_alternative_ik_branch_cannot_bypass_path_continuity(geometry):
    def fail(*args, **kwargs):
        raise DeviceError(
            ErrorCode.LIMIT_VIOLATION,
            "IK failed",
            details={"reason": "ik_no_verified_solution", "arm": "left"},
        )

    geometry.ik = fail
    geometry._ik_search = lambda *args, **kwargs: np.array([0.5, 0, 0, 0, 0, 0])
    with pytest.raises(DeviceError) as caught:
        geometry.plan(
            {"left": np.zeros(6)},
            {"left": {"target_position_m": [0.02, 0, 0], "target_rpy_rad": [0, 0, 0]}},
            segment_m=0.02,
            max_segments=24,
        )
    assert caught.value.details["reason"] == "ik_branch_discontinuity"
    assert caught.value.execution_outcome == "none"


def test_unknown_native_frame_does_not_advertise_world_pose():
    adapter = object.__new__(Adapter)
    adapter.config = NS(arms={})
    operation = {
        "error": {
            "details": {
                "orientation_alternative": {
                    "status": "verified_endpoint",
                    "frame": "unknown/base",
                }
            }
        }
    }
    result = adapter._planning_error(operation)["details"]["orientation_alternative"]
    assert result["status"] == "unmapped_native_frame" and "pose" not in result


def test_ik_prefix_retains_last_checked_group_waypoint(geometry):
    geometry.fk = lambda name, q: from_eef(q[:3], q[3:])
    geometry.fk_jacobian = lambda name, q: (geometry.fk(name, q), np.eye(6))
    original = geometry.ik

    def bounded(name, target, initial, **kwargs):
        if target[0, 3] > 0.04:
            raise DeviceError(
                ErrorCode.LIMIT_VIOLATION,
                "IK failed",
                details={"reason": "ik_no_verified_solution", "arm": name},
            )
        return original(name, target, initial, **kwargs)

    geometry.ik = bounded
    prefix = {}
    path = geometry.plan(
        {"left": np.zeros(6)},
        {
            "left": {"target_position_m": [0.08, 0, 0], "target_rpy_rad": [0, 0, 0]},
        },
        segment_m=0.02,
        max_segments=4,
        prefix=prefix,
    )
    assert 0 < prefix["verified_fraction"] <= 0.5
    assert prefix["planning_error"]["execution_outcome"] == "none"
    assert 0 < path[-1]["left"][0] <= 0.04 + 1e-8


def test_collision_rejection_never_returns_an_ik_prefix(geometry):
    geometry.fk = lambda name, q: from_eef(q[:3], q[3:])
    geometry.fk_jacobian = lambda name, q: (geometry.fk(name, q), np.eye(6))

    def check(rows, inflation=None):
        if rows["left"][0] > 0.04:
            raise DeviceError(ErrorCode.LIMIT_VIOLATION, "Collision clearance failed")

    geometry.check = check
    prefix = {}
    with pytest.raises(DeviceError, match="Collision clearance"):
        geometry.plan(
            {"left": np.zeros(6)},
            {
                "left": {
                    "target_position_m": [0.08, 0, 0],
                    "target_rpy_rad": [0, 0, 0],
                },
            },
            segment_m=0.02,
            max_segments=4,
            prefix=prefix,
        )
    assert not prefix
