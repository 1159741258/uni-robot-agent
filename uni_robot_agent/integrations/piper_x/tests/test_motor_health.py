"""Native feedback regression: no real CAN socket, SDK or model is constructed."""
from collections import deque
from types import SimpleNamespace
from unittest.mock import Mock, call, patch
import socket
import threading

import pytest

from uni_robot_agent.integrations.piper_x.body.core.contract import DeviceError
from uni_robot_agent.integrations.piper_x.environment import inspect as probe
from uni_robot_agent.integrations.piper_x.hardware import transport
from uni_robot_agent.integrations.piper_x.hardware.arms import ArmBody


def motor(code=64):
    return bytes([0, 230, 0, 30, 25, code, 0, 0])


def reader(monkeypatch):
    monkeypatch.setattr(transport.time, "monotonic", lambda: 100.01)
    monkeypatch.setattr(transport.time, "monotonic_ns", lambda: 100_010_000_000)
    obj = object.__new__(transport.PassiveCan)
    obj.lock = threading.Lock()
    obj.stop_event = threading.Event()
    obj.receive_error = None
    obj.socket_drops = 0
    obj.max_receive_delay_s = 0.
    obj._drain = lambda: True
    obj.max_age_s, obj.max_skew_s = .1, .025
    obj.window = probe.FeedbackWindow()
    for identifier in probe.FEEDBACK_IDS:
        data = bytes([1, 0, 1, 0, 0, 0, 0, 0]) if identifier == 0x2A1 else bytes(8)
        obj.window.accept(probe.CAN_FRAME.pack(identifier, 8, data), 100.)
    obj.window.latest.update({i: (100., motor()) for i in probe.JOINT_DRIVER_IDS})
    obj.history = deque({"joint_position_rad": [0.] * 6,
                         "timing": {"received_monotonic_ns": str(stamp)}}
                        for stamp in (99_990_000_000, 100_000_000_000))
    return obj


def body(feedback):
    obj = object.__new__(ArmBody)
    obj._blocked = threading.Event()
    obj._health_blocked = threading.Event()
    obj._readers = {"left": feedback}
    return obj


def test_healthy_feedback_keeps_arrival_and_motion_independent(monkeypatch):
    obj = reader(monkeypatch)
    result = body(obj)._require_feedback("left")
    assert result["controller_target_reached"] is True
    assert result["moving"] is False
    assert result["motors_enabled"] is True and result["fault"] is False
    assert len(result["joint_driver_status"]) == 6


@pytest.mark.parametrize("bit", [0, 1, 2, 3, 4, 5, 7])
def test_joint_fault_overrides_normal_controller_and_latches_admission(monkeypatch, bit):
    obj = reader(monkeypatch)
    obj.window.latest[0x265] = (100., motor(64 | (1 << bit)))
    state = obj.read()
    assert state["controller_fault"] is False and state["fault"] is True
    gate = body(obj)
    with pytest.raises(DeviceError, match="operator recovery"):
        gate._require_feedback("left")
    obj.window.latest[0x265] = (100., motor())
    with pytest.raises(DeviceError, match="remains blocked"):
        gate._require_feedback("left")


@pytest.mark.parametrize("identifier", probe.JOINT_DRIVER_IDS)
@pytest.mark.parametrize("problem", ["missing", "stale"])
def test_unavailable_motor_health_keeps_pose_visible_and_blocks_motion(monkeypatch, identifier, problem):
    obj = reader(monkeypatch)
    if problem == "missing":
        del obj.window.latest[identifier]
    else:
        obj.window.latest[identifier] = (99., motor())
    state = obj.read()
    assert state["controller_target_reached"] is True
    assert state["moving"] is False
    assert state["motors_enabled"] is None and state["fault"] is True
    assert hex(identifier) in state["joint_driver_status_error"]
    gate = body(obj)
    with pytest.raises(DeviceError, match="operator recovery"):
        gate._require_feedback("left")
    assert gate._blocked.is_set()


def test_disabled_motor_blocks_admission_and_writer_hold(monkeypatch):
    obj = reader(monkeypatch)
    obj.window.latest[0x261] = (100., motor(0))
    state = obj.read()
    assert state["motors_enabled"] is False
    with pytest.raises(DeviceError):
        body(obj)._require_feedback("left")
    writer = object.__new__(transport.SdkWriter)
    writer._stopped, writer._write_lock = threading.Event(), threading.Lock()
    writer.arm = Mock()
    with pytest.raises(RuntimeError):
        writer.stop(lambda: state)
    assert writer.arm.mock_calls == [] and writer._stopped.is_set()


@pytest.mark.parametrize("include_motors", [False, True])
def test_probe_preserves_pose_filter_and_explicitly_enables_motor_sampling(include_motors):
    bus = Mock(spec=["setsockopt", "bind", "settimeout", "recv"])
    ids = probe.ALL_FEEDBACK_IDS if include_motors else probe.FEEDBACK_IDS
    def payload(identifier):
        if identifier in probe.JOINT_DRIVER_IDS:
            return motor()
        return bytes([1, 0, 1, 0, 0, 0, 0, 0]) if identifier == 0x2A1 else bytes(8)
    bus.recv.side_effect = [probe.CAN_FRAME.pack(i, 8, payload(i)) for i in ids] + [TimeoutError()]
    constants = dict(PF_CAN=29, CAN_RAW=1, SOL_CAN_RAW=101, CAN_RAW_FILTER=1)
    with patch.multiple(probe.socket, create=True, **constants), patch.object(probe.socket, "socket") as factory:
        factory.return_value.__enter__.return_value = bus
        result = probe.inspect("fixture-can", duration=.01, include_motor_status=include_motors)
    filters = list(probe.CAN_FILTER.iter_unpack(bus.setsockopt.call_args.args[2]))
    assert filters == [(i, probe.STANDARD_DATA_MASK) for i in ids]
    assert result["feedback_complete_and_recent"]
    assert result["feedback_health_ok"] is include_motors
    assert result["motion_validated"] is False and result["probe_can_transmit_calls"] == 0


@pytest.mark.parametrize("healthy, exit_code", [(True, 0), (False, 2)])
def test_cli_always_requires_motor_health(capsys, healthy, exit_code):
    with patch.object(probe, "inspect", return_value={"feedback_health_ok": healthy}) as inspect:
        assert probe.main(["--interface", "fixture-can"]) == exit_code
    assert inspect.call_args.kwargs["include_motor_status"] is True


def test_unknown_motor_health_cannot_send_position_hold():
    writer = object.__new__(transport.SdkWriter)
    writer._stopped, writer._write_lock = threading.Event(), threading.Lock()
    writer.arm = Mock()
    with pytest.raises(RuntimeError):
        writer.stop(lambda: {"fault": False, "motors_enabled": None, "can_control": True, "joint_mode": True})
    assert writer.arm.mock_calls == []


def test_startup_waits_for_motor_subscription_without_latching(monkeypatch):
    obj = reader(monkeypatch)
    del obj.window.latest[0x261]
    gate = body(obj)
    with pytest.raises(probe.FeedbackUnavailable):
        gate._require_feedback("left", initializing=True)
    assert not gate._health_blocked.is_set() and not gate._blocked.is_set()
    obj.window.latest[0x261] = (100., motor())
    assert gate._require_feedback("left", initializing=True)["motors_enabled"] is True


def test_startup_does_not_wait_out_an_observed_fault(monkeypatch):
    obj = reader(monkeypatch)
    obj.window.latest[0x261] = (100., motor(65))
    gate = body(obj)
    with pytest.raises(DeviceError):
        gate._require_feedback("left", initializing=True)
    obj.window.latest[0x261] = (100., motor())
    with pytest.raises(DeviceError, match="remains blocked"):
        gate._require_feedback("left", initializing=True)


def recovering_body(monkeypatch):
    obj = reader(monkeypatch)
    gate = body(obj)
    gate.execute, gate._by_device = True, {"L": "left"}
    gate._planning_lock, gate._dispatch_lock, gate._stop_lock = [threading.Lock() for _ in range(3)]
    gate._blocked.set()
    gate._resume_stop_id = "confirmed-tracking-hold"
    gate._stop_receipt = {"stop_id": gate._resume_stop_id, "held_at_monotonic_ns": "99000000000"}
    writer = object.__new__(transport.SdkWriter)
    writer._stopped, writer._write_lock = threading.Event(), threading.Lock()
    writer._stopped.set()
    writer.arm = Mock()
    writer.arm.has_comm_error.return_value = False
    writer.calibration = SimpleNamespace(joint_lower=[-1.] * 6, joint_upper=[1.] * 6)
    gate._writers = {"left": writer}
    return obj, gate, writer


def test_tracking_hold_resumes_with_healthy_motors_without_replay(monkeypatch):
    _, gate, writer = recovering_body(monkeypatch)
    result = gate._resume_control(["L"], {"stop_id": gate._resume_stop_id}, threading.Event())
    assert result["resumed"] and result["hardware_command_sent"] is False
    assert not gate._blocked.is_set() and not writer._stopped.is_set()
    assert writer.arm.mock_calls == [call.has_comm_error()]


@pytest.mark.parametrize("problem", ["fault", "disabled", "missing", "stale"])
def test_health_failure_cannot_resume_with_a_tracking_receipt(monkeypatch, problem):
    obj, gate, writer = recovering_body(monkeypatch)
    if problem == "missing":
        del obj.window.latest[0x261]
    else:
        obj.window.latest[0x261] = (99. if problem == "stale" else 100.,
                                  motor(65 if problem == "fault" else 0 if problem == "disabled" else 64))
    token = gate._resume_stop_id
    with pytest.raises(DeviceError):
        gate._resume_control(["L"], {"stop_id": token}, threading.Event())
    obj.window.latest[0x261] = (100., motor())
    with pytest.raises(DeviceError, match="remains blocked"):
        gate._resume_control(["L"], {"stop_id": token}, threading.Event())
    assert gate._health_blocked.is_set() and gate._blocked.is_set() and writer._stopped.is_set()
    assert writer.arm.mock_calls == []


@pytest.mark.parametrize("enabled", [False, None])
@pytest.mark.parametrize("operation", ["configure_speed", "resume"])
def test_writer_rejects_disabled_or_unknown_motors_before_control_write(enabled, operation):
    writer = object.__new__(transport.SdkWriter)
    writer._stopped, writer._write_lock = threading.Event(), threading.Lock()
    writer.arm = Mock()
    data = {"fault": False, "motors_enabled": enabled, "moving": False,
            "can_control": True, "joint_mode": True, "controller_target_reached": True,
            "joints_rad": [0.] * 6}
    with pytest.raises(RuntimeError):
        if operation == "configure_speed":
            writer.configure_speed(20, lambda: data)
        else:
            writer.resume(lambda: data)
    assert writer.arm.mock_calls == []


def test_motor_frames_use_kernel_age_and_never_age_pose_history(monkeypatch):
    obj = reader(monkeypatch)
    monkeypatch.setattr(transport.time, "time_ns", lambda: 200_010_000_000)
    # A motor frame arriving now was queued in the kernel one second ago.
    ancillary = [(socket.SOL_SOCKET, transport.SO_TIMESTAMPNS, transport.TIMESPEC.pack(199, 10_000_000))]
    obj._accept_frame(probe.CAN_FRAME.pack(0x261, 8, motor()), ancillary, 0)
    assert obj.window.latest[0x261][0] == pytest.approx(99.01)
    fresh = [(socket.SOL_SOCKET, transport.SO_TIMESTAMPNS, transport.TIMESPEC.pack(200, 10_000_000))]
    obj._accept_frame(probe.CAN_FRAME.pack(0x2A7, 8, bytes(8)), fresh, 0)
    state = obj.read()
    assert state["fault"] is True and state["motors_enabled"] is None
    assert "0x261" in state["joint_driver_status_error"]
    assert state["timing"]["received_monotonic_ns"] == "100000000000"
    assert state["joints_rad"] == [0.] * 6


@pytest.mark.parametrize("identifier,length", [(0x80000261, 8), (0x40000261, 8), (0x261, 7)])
def test_invalid_motor_frame_cannot_replace_health_evidence(identifier, length):
    window = probe.FeedbackWindow()
    window.accept(probe.CAN_FRAME.pack(0x261, 8, motor(65)), 1.)
    window.accept(probe.CAN_FRAME.pack(identifier, length, motor()), 2.)
    assert window.latest[0x261] == (1., motor(65))
    assert window.ignored_frames == 1
