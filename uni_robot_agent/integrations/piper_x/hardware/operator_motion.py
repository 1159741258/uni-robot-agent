"""Typed native operator motion requests and all-arm target preparation."""
from __future__ import annotations

import math

import numpy as np
from pydantic import Field, model_validator

from uni_robot_agent.services.environment.contracts import Contract, FiniteFloat
from ..body.core.contract import DeviceError, ErrorCode


class RequestContext(Contract):
    profile_id: str = Field(min_length=1, max_length=100)
    profile_sha256: str = Field(pattern=r"^[0-9a-f]{64}$")


class OperatorMotionRequest(Contract):
    duration_s: FiniteFloat = Field(default=.2, ge=.1, le=1500, strict=True)
    max_duration_s: FiniteFloat = Field(default=60., ge=.1, le=1500, strict=True)
    start_joint_intervals: dict[str, list[tuple[FiniteFloat, FiniteFloat]]] | None = None
    joint_tolerance_rad: FiniteFloat | None = Field(default=None, gt=0, le=.2, strict=True)
    gripper_tolerance: FiniteFloat | None = Field(default=None, gt=0, lt=.5, strict=True)
    request_context: RequestContext | None = None

    @model_validator(mode="after")
    def bounds(self):
        if self.duration_s > self.max_duration_s:
            raise ValueError("Requested duration exceeds the operation budget")
        if self.start_joint_intervals is not None:
            for intervals in self.start_joint_intervals.values():
                if len(intervals) != 6 or any(low > high for low, high in intervals):
                    raise ValueError("Start envelopes require six ordered joint intervals")
        return self


class JointTarget(Contract):
    joints_rad: list[FiniteFloat] = Field(min_length=6, max_length=6)
    gripper_opening: FiniteFloat | None = Field(default=None, ge=0, le=1, strict=True)


class JointGroupRequest(OperatorMotionRequest):
    targets: dict[str, JointTarget] = Field(min_length=1)


class GripperGroupRequest(OperatorMotionRequest):
    openings: dict[str, FiniteFloat] = Field(min_length=1)

    @model_validator(mode="after")
    def openings_valid(self):
        if any(not 0 <= opening <= 1 for opening in self.openings.values()):
            raise ValueError("Gripper openings must be in [0, 1]")
        return self


class JointZeroRequest(OperatorMotionRequest):
    arms: list[str] = Field(min_length=1)

    @model_validator(mode="after")
    def distinct(self):
        if len(set(self.arms)) != len(self.arms):
            raise ValueError("Select distinct arm device IDs")
        return self


REQUEST_MODELS = {"move_joints_group": JointGroupRequest, "set_gripper_group": GripperGroupRequest,
                  "joint_zero": JointZeroRequest}


def parse_request(procedure: str, params: dict) -> OperatorMotionRequest:
    try:
        return REQUEST_MODELS[procedure].model_validate(params)
    except (ValueError, TypeError) as error:
        raise DeviceError(ErrorCode.INVALID_ARGUMENTS, str(error), stage="preflight") from error


def procedure_params(procedure: str) -> dict:
    schema = REQUEST_MODELS[procedure].model_json_schema()
    definitions = schema.get("$defs", {})
    def expand(value):
        if isinstance(value, dict):
            if "$ref" in value:
                return expand(definitions[value["$ref"].rsplit("/", 1)[-1]])
            return {k: expand(v) for k, v in value.items()}
        if isinstance(value, list):
            return [expand(v) for v in value]
        return value
    return expand(schema["properties"])


def normalized_gripper_feedback(calibration, data: dict) -> float:
    """Normalize measured width within the native one-millimetre feedback margin."""
    width = data["agx_gripper"].get("width_m")
    low, high = calibration.gripper_closed_m, calibration.gripper_open_m
    if type(width) not in (int, float) or not math.isfinite(width) or not low - .001 <= width <= high + .001:
        raise ValueError("Gripper mode or calibration mismatch")
    return float(np.clip((width - low) / (high - low), 0, 1))


def prepare(installation, request: OperatorMotionRequest, before: dict):
    """Resolve selected native devices while holding every unselected arm."""
    try:
        by_device = {a.device_id: name for name, a in installation.robot.arms.items()}
        if request.start_joint_intervals is not None:
            if set(request.start_joint_intervals) != set(by_device):
                raise ValueError("Start envelopes must cover every arm device")
            for device, intervals in request.start_joint_intervals.items():
                if any(not low <= q <= high for q, (low, high) in zip(before[by_device[device]]["joints_rad"], intervals)):
                    raise ValueError("Measured joints are outside the requested start envelope")
        selected = (request.targets if isinstance(request, JointGroupRequest) else request.openings
                    if isinstance(request, GripperGroupRequest) else request.arms)
        if set(selected) - set(by_device):
            raise ValueError("Unknown arm device in operator request")
        limits = installation.robot.tracking_limits
        if request.joint_tolerance_rad is not None and request.joint_tolerance_rad > limits.settle_joint_rad:
            raise ValueError("Requested joint tolerance exceeds native settling tolerance")
        if request.gripper_tolerance is not None and request.gripper_tolerance > limits.settle_gripper_opening:
            raise ValueError("Requested gripper tolerance exceeds native settling tolerance")
        targets = {}
        for device, name in by_device.items():
            data = before[name]
            if data["moving"] is not False:
                raise ValueError("Operator motion requires every arm stationary")
            calibration = installation.calibration.arms[name]
            opening = normalized_gripper_feedback(calibration, data)
            target = {"hold_joints": list(data["joints_rad"]), "gripper_opening": opening,
                      "preserve_gripper": True, "duration_s": request.duration_s}
            if device in selected:
                if isinstance(request, JointGroupRequest):
                    target.pop("hold_joints")
                    target["target_joints_rad"] = request.targets[device].joints_rad
                    goal_opening = request.targets[device].gripper_opening
                elif isinstance(request, JointZeroRequest):
                    target.pop("hold_joints")
                    target["target_joints_rad"] = [0.] * 6
                    goal_opening = 1.
                else:
                    goal_opening = request.openings[device]
                if goal_opening is not None:
                    target.update(gripper_opening=goal_opening, preserve_gripper=False)
            targets[name] = target
        return request, targets
    except (ValueError, KeyError, TypeError) as error:
        raise DeviceError(ErrorCode.INVALID_ARGUMENTS, str(error), stage="preflight") from error
