"""Versioned SDK writes and passive SocketCAN feedback; no bridge dependency.

Kernel RX timestamp handling adapts ARX ONE's can_feedback.py, MIT.
"""
from __future__ import annotations

from collections import deque
import hashlib
import inspect
from pathlib import Path
import select
import socket
import struct
import threading
import time

import numpy as np

from ..body.core.arm.contract import RECOVERY_FEEDBACK_TOLERANCES_RAD
from ..environment.inspect import (
    ALL_FEEDBACK_IDS, CAN_FILTER, CAN_FRAME, FEEDBACK_IDS, STANDARD_DATA_MASK,
    FeedbackUnavailable, FeedbackWindow,
)
from uni_robot_agent.integrations.piper_x.body.core.timing import host_clock_id

SO_TIMESTAMPNS = getattr(socket, "SO_TIMESTAMPNS", 35)
SO_RXQ_OVFL = getattr(socket, "SO_RXQ_OVFL", 40)
TIMESPEC = struct.Struct("=qq")
# Release the receive lock regularly even if the CAN producer never falls idle.
RECEIVE_BATCH_SIZE = 32
# Low-speed motor status arrives every 50 ms, unlike the 5 ms pose stream.
# Two status periods bound fault detection without expiring a healthy frame
# at the same instant its successor is due. Pose age/skew stay installation-bound.
MOTOR_FEEDBACK_MAX_AGE_S = .1


def kernel_received_at(ancillary: list[tuple[int, int, bytes]], realtime_ns: int,
                       monotonic_ns: int) -> int:
    """Adapt ARX X5's kernel-RX freshness contract; retain integer nanoseconds."""
    for level, kind, data in ancillary:
        if level == socket.SOL_SOCKET and kind == SO_TIMESTAMPNS and len(data) == TIMESPEC.size:
            seconds, nanos = TIMESPEC.unpack(data)
            age = realtime_ns - (seconds * 1_000_000_000 + nanos)
            if seconds >= 0 and 0 <= nanos < 1_000_000_000 and age >= -1_000_000:
                return monotonic_ns - max(0, age)
    raise FeedbackUnavailable("Missing, invalid or future kernel CAN timestamp", "feedback_timestamp_invalid")


class PassiveCan:
    """Receive-only feedback. Host receive times are not controller source times."""

    def __init__(self, interface, *, max_age_s, max_skew_s):
        self.max_age_s, self.max_skew_s = max_age_s, max_skew_s
        self.window = FeedbackWindow()
        self.lock = threading.Lock()
        self.history = deque(maxlen=512)
        self.stop_event = threading.Event()
        self.receive_error = None
        self.receive_error_reason = None
        self.socket_drops = 0
        self.max_receive_delay_s = 0.
        self.bus = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            self.bus.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                b"".join(CAN_FILTER.pack(i, STANDARD_DATA_MASK) for i in ALL_FEEDBACK_IDS))
            self.bus.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 2 * 1024 * 1024)
            self.bus.setsockopt(socket.SOL_SOCKET, SO_TIMESTAMPNS, 1)
            self.bus.setsockopt(socket.SOL_SOCKET, SO_RXQ_OVFL, 1)
            self.bus.bind((interface,))
            self.bus.setblocking(False)
        except BaseException:
            self.bus.close()
            raise
        self.thread = threading.Thread(target=self._receive, daemon=True, name=f"piper-feedback-{interface}")
        self.thread.start()

    def _receive(self):
        while not self.stop_event.is_set():
            try:
                if select.select([self.bus], [], [], .05)[0]:
                    with self.lock:
                        self._drain()
            except OSError as error:
                with self.lock:
                    self.receive_error = str(error)
                    self.stop_event.set()
                return

    def _drain(self) -> bool:
        """Consume a bounded batch under the lock. Only EAGAIN proves the queue empty."""
        ancillary_size = socket.CMSG_SPACE(TIMESPEC.size) + socket.CMSG_SPACE(4)
        for _ in range(RECEIVE_BATCH_SIZE):
            try:
                frame, ancillary, flags, _ = self.bus.recvmsg(CAN_FRAME.size, ancillary_size)
            except BlockingIOError:
                return True
            self._accept_frame(frame, ancillary, flags)
        return False

    def _accept_frame(self, frame, ancillary, flags):
        before = time.monotonic_ns()
        wall, mono = time.time_ns(), time.monotonic_ns()
        try:
            if len(frame) != CAN_FRAME.size or flags & (socket.MSG_TRUNC | socket.MSG_CTRUNC):
                raise FeedbackUnavailable("Truncated CAN feedback or timestamp", "feedback_timestamp_invalid")
            if flags & socket.MSG_DONTROUTE:
                return
            received = kernel_received_at(ancillary, wall, mono)
            for level, kind, data in ancillary:
                if level == socket.SOL_SOCKET and kind == SO_RXQ_OVFL and len(data) == 4:
                    self.socket_drops = max(self.socket_drops, struct.unpack("=I", data)[0])
        except FeedbackUnavailable as error:
            self.receive_error = str(error)
            self.receive_error_reason = error.details['reason']
            self.window.latest.clear()
            return
        self.max_receive_delay_s = max(self.max_receive_delay_s, (mono - received) / 1e9)
        self.window.accept(frame, received / 1e9)
        identifier, length, _ = CAN_FRAME.unpack(frame)
        if identifier != 0x2A7 or length != 8:
            return
        report = self.window.report(now=mono / 1e9, elapsed=1,
            max_age=self.max_age_s, max_skew=self.max_skew_s,
            motor_max_age=MOTOR_FEEDBACK_MAX_AGE_S)
        if not report["feedback_complete_and_recent"]:
            return
        self.receive_error = None
        self.receive_error_reason = None
        # Timestamp the complete observation by its oldest fragment.
        # Queued pre-command fragments cannot acknowledge a new command.
        # Slower motor status has its own age bound, never a pose timestamp.
        received = round(min(self.window.latest[i][0] for i in FEEDBACK_IDS) * 1e9)
        source_wall = wall - (mono - received)
        self.history.append({"joint_position_rad": report["decoded_feedback"]["joints_rad"],
            "timing": {"clock_id": host_clock_id(), "source_clock": "unix_realtime",
                "source_semantics": "host_can_kernel_receive", "source_timestamp_ns": str(source_wall),
                "received_realtime_ns": str(source_wall), "received_monotonic_ns": str(received),
                "clock_pair_span_ns": str(mono - before)}})

    def read(self):
        # A reader may run between fragments of a CAN update. Wait only for
        # new valid data; never extend sample age/skew or substitute a cache.
        deadline = time.monotonic() + min(.025, self.max_age_s, self.max_skew_s)
        while True:
            try:
                return self._read_once()
            except FeedbackUnavailable:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise
                time.sleep(min(.001, remaining))

    def _read_once(self):
        with self.lock:
            if self.stop_event.is_set():
                raise FeedbackUnavailable(self.receive_error or "CAN feedback receiver stopped")
            # Participate in draining so a fresh burst need not wait for the
            # background thread to be scheduled between two reader polls.
            try:
                caught_up = self._drain()
            except OSError as error:
                raise FeedbackUnavailable(str(error)) from error
            if self.receive_error or not caught_up:
                raise FeedbackUnavailable(self.receive_error or "CAN receive backlog pending",
                                          (self.receive_error_reason or "feedback_receive_error")
                                          if self.receive_error else "feedback_backlog",
                                          socket_drops=self.socket_drops, max_receive_delay_s=self.max_receive_delay_s)
            report = self.window.report(now=time.monotonic(), elapsed=1,
                max_age=self.max_age_s, max_skew=self.max_skew_s,
                motor_max_age=MOTOR_FEEDBACK_MAX_AGE_S)
            if not report["feedback_complete_and_recent"] or len(self.history) < 2:
                missing, stale, skew = report["missing_ids"], report["stale_ids"], report["receive_skew_s"]
                reason = ("feedback_missing" if missing else "feedback_stale" if stale else
                          "feedback_skew" if skew is not None and skew > self.max_skew_s else "feedback_history_incomplete")
                raise FeedbackUnavailable("CAN feedback is incomplete, stale or incoherent: "
                    f"missing={missing}, stale={stale}, skew_s={skew}, joint_samples={len(self.history)}",
                    reason, missing_ids=missing, stale_ids=stale, receive_skew_s=skew,
                    receive_ages_s={key: frame["last_receive_age_s"] for key, frame in report["frames"].items()},
                    joint_samples=len(self.history), socket_drops=self.socket_drops,
                    max_receive_delay_s=self.max_receive_delay_s)
            d = report["decoded_feedback"]
            history = list(self.history)
            recent = [h for h in history if int(history[-1]["timing"]["received_monotonic_ns"])
                      - int(h["timing"]["received_monotonic_ns"]) <= 150_000_000]
            age = (time.monotonic_ns() - int(history[-1]["timing"]["received_monotonic_ns"])) / 1e9
            if age > self.max_age_s:
                raise FeedbackUnavailable("Joint feedback stopped", "feedback_stale", joint_age_s=age)
            control = report["controller_status"]
            measured_motion = np.ptp(np.array([h["joint_position_rad"] for h in recent]), axis=0).max() > .001
            return {**d, "timing": history[-1]["timing"], "joint_history": history, "age_s": age,
                    "timestamp_source": "kernel_rx_realtime_to_monotonic",
                    "socket_drops": self.socket_drops, "max_receive_delay_s": self.max_receive_delay_s,
                    # Target arrival is a controller diagnostic, not velocity.
                    # After manual recovery it may remain false while joints are still.
                    "moving": bool(measured_motion),
                    **control,
                    "joint_driver_status": report["joint_driver_status"],
                    "joint_driver_status_error": report["joint_driver_status_error"],
                    "motor_feedback_max_age_s": report["max_motor_receive_age_s"],
                    "motors_enabled": report["motors_enabled"],
                    "motor_fault": report["motor_fault"],
                    "fault": (control["controller_fault"] or report["motor_fault"] is not False)}

    def close(self):
        self.stop_event.set()
        self.thread.join(timeout=1)
        self.bus.close()


class SdkWriter:
    """Writes only after commissioning. Never enable, reset or select a new mode.

    A send error may occur after frames left the host. Callers must interrupt
    the group and classify the result as unknown, never repeat this write.
    Interruption holds fresh measured joints; the vendor damped E-stop releases
    position holding and must not be used for software cancellation or cleanup.
    """

    def __init__(self, installation, name):
        import pyAgxArm
        from pyAgxArm import AgxArmFactory, create_agx_arm_config
        m, r = installation.model, installation.robot
        c = installation.calibration.arms[name]
        installation.require_motion()
        if pyAgxArm.__version__ != m.sdk_version:
            raise ValueError("Piper SDK version mismatch")
        # Model joint_names bind URDF joints in CAN motor order. SDK keys are
        # protocol names, independent of the URDF's spelling.
        sdk_limits = {f"joint{index}": [lo, hi] for index, (lo, hi) in
                      enumerate(zip(c.joint_lower, c.joint_upper), 1)}
        config = create_agx_arm_config(robot="piper_x", firmeware_version=m.firmware_profile.lower(),
            channel=installation.host.arms[r.arms[name].binding].interface, interface="socketcan",
            joint_limits=sdk_limits)
        self.calibration = c
        self._allow_boundary_feedback = r.motion_validation == "command_limits"
        self.arm = AgxArmFactory.create_arm(config)
        self._write_lock = threading.Lock()
        self._stopped = threading.Event()
        try:
            # Pin the implementation that actually supplies move_j, not a wrapper file.
            source = Path(inspect.getsourcefile(self.arm.move_j)).read_bytes()
            if hashlib.sha256(source).hexdigest() != m.sdk_driver_sha256:
                raise ValueError("Piper SDK driver hash mismatch")
            self.arm.set_auto_set_motion_mode_enabled(False)
            self.arm.set_joint_limits_enabled(True)
            self.arm.connect()
            # Bound the SDK's public communication send operation. Its default
            # timeout is None; a stop must not wait indefinitely behind CAN I/O.
            comm = self.arm.get_context().get_comm()
            send = comm.send
            comm.send = lambda msg, timeout=None: send(msg, timeout=.05)
            # The SDK discards firmware fragments until its receive FPS is positive.
            deadline = time.monotonic() + 2.
            while self.arm.get_fps() <= 0:
                if time.monotonic() >= deadline:
                    raise ValueError("SDK feedback did not become ready before firmware query")
                time.sleep(.01)
            observed = self.arm.get_firmware()
            if not isinstance(observed, dict) or observed.get("software_version") != m.firmware_version:
                raise ValueError("Live firmware differs from commissioned firmware")
            self.gripper = self.arm.init_effector("agx_gripper")
        except BaseException:
            self.arm.disconnect()
            raise

    def configure_speed(self, percent, feedback):
        """Apply an explicit installation speed only at a verified idle J target.

        The SDK speed setter uses an invalid-mode sentinel. Restore the already
        observed J mode immediately; do not change MIT mode or send a target.
        Firmware has no speed-percent readback, so report requested, not verified.
        """
        if type(percent) is not int or not 1 <= percent <= 100:
            raise ValueError("Expected an integer native speed percent in [1, 100]")
        with self._write_lock:
            before = feedback()
            def stationary(data):
                return (data["moving"] is False and not data["fault"] and data.get("motors_enabled") is True and data["can_control"]
                        and data["joint_mode"] and data["controller_target_reached"] is True)
            if self._stopped.is_set() or not stationary(before):
                raise RuntimeError("Native speed configuration requires an idle reached J target")
            self.arm.set_speed_percent(percent)
            if self.arm.has_comm_error():
                raise RuntimeError("Native speed-setting transmission outcome is unknown")
            self.arm.set_motion_mode('j')
            if self.arm.has_comm_error():
                raise RuntimeError("Native J-mode restoration outcome is unknown")
            previous_stamp = int(before["timing"]["received_monotonic_ns"])
            for _ in range(3):
                time.sleep(.05)
                after = feedback()
                stamp = int(after["timing"]["received_monotonic_ns"])
                if (not stationary(after) or
                        stamp <= previous_stamp or
                        np.max(np.abs(np.asarray(after["joints_rad"]) - before["joints_rad"])) > .002):
                    raise RuntimeError("Native speed configuration did not preserve fresh stationary feedback")
                previous_stamp = stamp
            return {"requested_percent": percent, "readback_percent": None, "stationary_verified": True}

    def move(self, joints, opening_m, effort):
        with self._write_lock:
            if self._stopped.is_set():
                raise RuntimeError("Writer stopped; no further targets are admitted")
            c = self.calibration
            q = np.asarray(joints, dtype=float)
            if (q.shape != (6,) or not np.isfinite(q).all()
                    or np.any(q < c.joint_lower) or np.any(q > c.joint_upper)
                    or opening_m is not None and not c.gripper_closed_m <= opening_m <= c.gripper_open_m
                    or not 0 < effort <= c.gripper_effort):
                raise ValueError("SDK target exceeds commissioned joint or gripper bounds")
            self.arm.move_j(list(joints))
            if self.arm.has_comm_error():
                raise RuntimeError("SDK CAN write outcome is unknown")
            if opening_m is None:
                return
            if self._stopped.is_set():
                raise RuntimeError("Stop requested between joint and gripper dispatch")
            self.gripper.move_gripper_m(value=float(opening_m), force=float(effort))
            if self.arm.has_comm_error():
                raise RuntimeError("SDK gripper write outcome is unknown")

    def stop(self, feedback):
        """Latch out motion and hold fresh joints without changing torque mode.

        Read feedback under the write lock, after any in-flight frame batch.
        Preserve the gripper command. Unknown feedback or a failed send remains
        unknown: never fall back to damping, reset, enable, or a cached target.
        """
        self._stopped.set()
        with self._write_lock:
            self._stopped.set()
            data = feedback()
            if (data["fault"] or data.get("motors_enabled") is not True
                    or not data["can_control"] or not data["joint_mode"]):
                raise RuntimeError("Position hold unavailable in the current controller state")
            measured = np.asarray(data["joints_rad"], dtype=float)
            if measured.shape != (6,) or not np.isfinite(measured).all():
                raise RuntimeError("Position hold requires six finite measured joints")
            c = self.calibration
            lower, upper = np.asarray(c.joint_lower), np.asarray(c.joint_upper)
            tolerance = (np.minimum(RECOVERY_FEEDBACK_TOLERANCES_RAD, c.motion_limits.joint_step_rad)
                         if self._allow_boundary_feedback else 0.)
            if np.any(measured < lower - tolerance) or np.any(measured > upper + tolerance):
                raise RuntimeError("Position hold would exceed the allowed correction from measured joints")
            target = np.clip(measured, lower, upper).tolist()
            self.arm.move_j(target)
            if self.arm.has_comm_error():
                raise RuntimeError("Position-hold transmission outcome is unknown")
        return {"stop_requested": True, "hold_command_sent": True,
                "measured_joints_rad": measured.tolist(), "joint_target_rad": target,
                "feedback_timing": data["timing"],
                "mode": "measured_position_hold", "physical_stop_guaranteed": False}

    def block(self):
        """Close write admission while retaining the current controller target."""
        self._stopped.set()

    def resume(self, feedback):
        """Reopen admission after fresh stationary feedback, without sending targets."""
        with self._write_lock:
            data = feedback()
            q = np.asarray(data["joints_rad"], dtype=float)
            tolerance = RECOVERY_FEEDBACK_TOLERANCES_RAD if getattr(self, "_allow_boundary_feedback", False) else 0.
            if (data["fault"] or data.get("motors_enabled") is not True
                    or not data["can_control"] or not data["joint_mode"]
                    or data["moving"] is not False or self.arm.has_comm_error()
                    or q.shape != (6,) or not np.isfinite(q).all()
                    or np.any(q < np.asarray(self.calibration.joint_lower) - tolerance)
                    or np.any(q > np.asarray(self.calibration.joint_upper) + tolerance)):
                raise RuntimeError("Fresh stationary fault-free joint control is required to resume")
            self._stopped.clear()

    def close(self):
        self.arm.disconnect()
