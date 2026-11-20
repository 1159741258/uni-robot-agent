"""Receive-only Piper feedback inspection on an already configured SocketCAN bus.

This operator diagnostic does not construct a vendor controller, send CAN frames,
change the interface, or grant motion clearance. See the integration README for scope
and the pinned vendor protocol reference. This file can run standalone using
only the standard library, without installing the harness or native SDK.
"""
from __future__ import annotations

import argparse
from collections import Counter
import json
import math
import re
import socket
import struct
import time
from typing import Any


FEEDBACK_IDS = tuple(range(0x2A1, 0x2A9))
JOINT_DRIVER_IDS = tuple(range(0x261, 0x267))
ALL_FEEDBACK_IDS = (*FEEDBACK_IDS, *JOINT_DRIVER_IDS)
JOINT_DRIVER_FLAGS = (
    "voltage_too_low", "motor_overheating", "driver_overcurrent",
    "driver_overheating", "collision_protection", "driver_error",
    "enabled", "stall_protection",
)
CAN_FRAME = struct.Struct("=IB3x8s")
CAN_FILTER = struct.Struct("=II")
# CAN_ERR_FLAG must not appear here: SocketCAN treats it as an error subscription.
STANDARD_DATA_MASK = 0xC00007FF
MILLIDEGREE_TO_RAD = math.pi / 180_000
PROTOCOL_REFERENCE = "pyAgxArm@e7aef17d54cac80cbaeb1b4110ab3d8f1337a95b"


class FeedbackUnavailable(RuntimeError):
    """No coherent sample currently satisfies the configured receive bounds."""

    def __init__(self, message, reason="feedback_unavailable", **details):
        super().__init__(message)
        self.details = {"reason": reason, **details}


def joint_driver_status(frames: dict[int, tuple[float, bytes]], *, now: float,
                        max_age_s: float) -> list[dict]:
    """Decode all six motor frames with independent receive-age requirements.

    Shared by the standalone probe and native admission. Low-speed status must
    not change the skew calculation or sampling of coherent pose fragments.
    """
    missing = [hex(i) for i in JOINT_DRIVER_IDS if i not in frames]
    stale = [hex(i) for i in JOINT_DRIVER_IDS if i in frames and now - frames[i][0] > max_age_s]
    if missing or stale:
        raise FeedbackUnavailable(f"Joint driver feedback unavailable: missing={missing}, stale={stale}")
    result = []
    for identifier in JOINT_DRIVER_IDS:
        stamp, payload = frames[identifier]
        code = payload[5]
        result.append({
            "joint": identifier - 0x260, "status_code": code,
            "receive_age_s": max(0., now - stamp),
            "voltage_v": int.from_bytes(payload[:2], "big") * .1,
            "driver_temperature_c": int.from_bytes(payload[2:4], "big", signed=True),
            "motor_temperature_c": int.from_bytes(payload[4:5], "big", signed=True),
            **{flag: bool(code & (1 << bit)) for bit, flag in enumerate(JOINT_DRIVER_FLAGS)},
        })
    return result


def controller_status(payload: bytes) -> dict:
    """Decode controller diagnostics without claiming measured motion or stop."""
    return {"controller_fault": payload[1] != 0 or payload[6:8] != b"\x00\x00",
            "controller_motion_status_code": payload[4],
            "controller_target_reached": payload[4] == 0 if payload[4] in (0, 1) else None,
            "can_control": payload[0] == 1, "joint_mode": payload[2] == 1}


class FeedbackWindow:
    """Track each feedback fragment separately, without synthesizing missing data."""

    def __init__(self) -> None:
        self.latest: dict[int, tuple[float, bytes]] = {}
        self.counts: Counter[int] = Counter()
        self.ignored_frames = 0

    def accept(self, frame: bytes, received_at: float) -> None:
        if len(frame) != CAN_FRAME.size:
            self.ignored_frames += 1
            return
        identifier, length, payload = CAN_FRAME.unpack(frame)
        # Extended, remote and error frames must not alias standard feedback IDs.
        if identifier not in ALL_FEEDBACK_IDS or length != 8:
            self.ignored_frames += 1
            return
        self.latest[identifier] = (received_at, payload)
        self.counts[identifier] += 1

    def report(self, *, now: float, elapsed: float, max_age: float, max_skew: float,
               motor_max_age: float | None = None) -> dict[str, Any]:
        motor_max_age = max_age if motor_max_age is None else motor_max_age
        missing = [identifier for identifier in FEEDBACK_IDS if identifier not in self.latest]
        ages = {identifier: max(0.0, now - stamp) for identifier, (stamp, _) in self.latest.items()}
        stale = [identifier for identifier in FEEDBACK_IDS if identifier in ages and ages[identifier] > max_age]
        stamps = [self.latest[identifier][0] for identifier in FEEDBACK_IDS if identifier in self.latest]
        skew = max(stamps) - min(stamps) if stamps else None
        recent = not missing and not stale and skew is not None and skew <= max_skew
        motor_error = None
        try:
            motors = joint_driver_status(self.latest, now=now, max_age_s=motor_max_age)
        except FeedbackUnavailable as error:
            motors, motor_error = None, str(error)
        control = controller_status(self.latest[0x2A1][1]) if recent else None
        enabled = all(row["enabled"] for row in motors) if motors is not None else None
        fault = any(row["status_code"] & 0xBF for row in motors) if motors is not None else None
        # Incomplete feedback is unknown, but a fresh observed fault or disabled
        # motor must not disappear merely because another motor frame is missing.
        if motors is None:
            codes = [payload[5] for identifier, (stamp, payload) in self.latest.items()
                     if identifier in JOINT_DRIVER_IDS and now - stamp <= motor_max_age]
            if any(code & 0xBF for code in codes):
                fault = True
            if any(not code & 0x40 for code in codes):
                enabled = False
        health_ok = bool(recent and motors is not None and enabled and not fault
                         and not control["controller_fault"] and control["can_control"] and control["joint_mode"])
        return {
            "protocol_reference": PROTOCOL_REFERENCE,
            "expected_robot_family": "piper_x",
            "hardware_identity_verified": False,
            "firmware_verified": False,
            "motion_validated": False,
            "timestamp_basis": "host_monotonic_receive; not device measurement time",
            "elapsed_s": elapsed,
            "feedback_complete_and_recent": recent,
            "motor_feedback_complete_and_recent": motors is not None,
            "joint_driver_status": motors,
            "joint_driver_status_error": motor_error,
            "motors_enabled": enabled,
            "motor_fault": fault,
            "controller_status": control,
            "feedback_health_ok": health_ok,
            "max_receive_age_s": max_age,
            "max_motor_receive_age_s": motor_max_age,
            "max_receive_skew_s": max_skew,
            "receive_skew_s": skew,
            "missing_ids": [hex(identifier) for identifier in missing],
            "stale_ids": [hex(identifier) for identifier in stale],
            "frames": {
                hex(identifier): {
                    "count": self.counts[identifier],
                    "receive_hz": self.counts[identifier] / elapsed if elapsed > 0 else 0.0,
                    "last_receive_age_s": ages[identifier],
                    "last_payload_hex": payload.hex(),
                }
                for identifier, (_, payload) in sorted(self.latest.items())
            },
            "ignored_frames": self.ignored_frames,
            # Keep incomplete/stale raw evidence, but do not present it as a current pose.
            "decoded_feedback": self._decode() if recent else None,
        }

    def _decode(self) -> dict[str, Any]:
        def pair(identifier: int) -> tuple[int, int]:
            return struct.unpack(">ii", self.latest[identifier][1])

        xyz_rpy = [value for identifier in (0x2A2, 0x2A3, 0x2A4) for value in pair(identifier)]
        joints = [value * MILLIDEGREE_TO_RAD for identifier in (0x2A5, 0x2A6, 0x2A7)
                  for value in pair(identifier)]
        value, force, status, mode = struct.unpack(">ihBB", self.latest[0x2A8][1])
        gripper: dict[str, Any] = {"mode_code": mode, "status_code": status, "force_n": force * .001}
        if mode == 0:
            gripper["width_m"] = value * 1e-6
        elif mode == 1:
            gripper["angle_rad"] = value * MILLIDEGREE_TO_RAD
        else:
            gripper["uninterpreted_value"] = value
        return {
            "joints_rad": joints,
            "flange_position_m": [value * 1e-6 for value in xyz_rpy[:3]],
            "flange_rpy_rad": [value * MILLIDEGREE_TO_RAD for value in xyz_rpy[3:]],
            "pose_frame": "native controller base/flange; no public grasp-site conversion",
            "agx_gripper": gripper,
            "arm_status_payload_hex": self.latest[0x2A1][1].hex(),
        }


def inspect(interface: str, *, duration: float = 1.0, max_age: float = .1,
            max_skew: float = .025, include_motor_status: bool = False) -> dict[str, Any]:
    """Sample passive feedback; opt into motor frames for full health diagnostics.

    The existing Python call retains its pose-only filter. The CLI explicitly
    requests motor status; pose completeness never certifies motor health.
    """
    if not re.fullmatch(r"[A-Za-z0-9_.-]{1,15}", interface):
        raise ValueError("Expected a Linux CAN interface name of 1 to 15 characters")
    for name, value in (("duration", duration), ("max_age", max_age), ("max_skew", max_skew)):
        if not math.isfinite(value) or not 0 < value <= 30:
            raise ValueError(f"{name} must be finite, positive and at most 30 seconds")
    if not hasattr(socket, "PF_CAN"):
        raise RuntimeError("Receive-only inspection requires Linux SocketCAN")
    feedback = FeedbackWindow()
    # Raw sockets do not reconfigure bitrate, enable devices or emit application frames.
    with socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as bus:
        identifiers = ALL_FEEDBACK_IDS if include_motor_status else FEEDBACK_IDS
        filters = b"".join(CAN_FILTER.pack(identifier, STANDARD_DATA_MASK) for identifier in identifiers)
        bus.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filters)
        bus.bind((interface,))
        start = time.monotonic()
        deadline = start + duration
        while (remaining := deadline - time.monotonic()) > 0:
            bus.settimeout(remaining)
            try:
                frame = bus.recv(CAN_FRAME.size)
            except TimeoutError:
                break
            feedback.accept(frame, time.monotonic())
        now = time.monotonic()
    return {
        "schema_version": 2,
        "interface": interface,
        "probe_can_transmit_calls": 0,
        "transmit_scope": "this probe only; other processes may still control this bus",
        **feedback.report(now=now, elapsed=now - start, max_age=max_age, max_skew=max_skew),
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--interface", required=True, help="Existing SocketCAN interface; never reconfigured")
    parser.add_argument("--duration", type=float, default=1.0, help="Receive window in seconds (0, 30]")
    parser.add_argument("--max-age", type=float, default=.1, help="Maximum host receive age in seconds")
    parser.add_argument("--max-skew", type=float, default=.025, help="Maximum host receive skew in seconds")
    args = parser.parse_args(argv)
    try:
        report = inspect(args.interface, duration=args.duration, max_age=args.max_age,
                         max_skew=args.max_skew, include_motor_status=True)
    except (OSError, RuntimeError, ValueError) as error:
        print(json.dumps({"error": str(error), "motion_validated": False}))
        return 1
    print(json.dumps(report, indent=2, allow_nan=False))
    return 0 if report["feedback_health_ok"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
