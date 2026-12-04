"""Native feedback regression: no real CAN socket, SDK or model is constructed."""
from collections import deque
from types import SimpleNamespace
from unittest.mock import Mock, call, patch
import socket
import threading

import pytest

from uni_robot_agent.integrations.piper_x.body.core.contract import DeviceError, ErrorCode
from uni_robot_agent.integrations.piper_x.environment import inspect as probe
from uni_robot_agent.integrations.piper_x.environment.adapter import Adapter
from uni_robot_agent.integrations.piper_x.environment.control import Control, OperationInterrupted, PreflightBlocked
from uni_robot_agent.integrations.piper_x.hardware import arms, transport
from uni_robot_agent.integrations.piper_x.hardware.arms import ArmBody
from uni_robot_agent.services.environment.contracts import ArmState, EnvironmentState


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
    obj._controller_blocked = threading.Event()
    obj._readers = {"left": feedback}
    return obj


def test_healthy_feedback_keeps_arrival_and_motion_independent(monkeypatch):
    obj = reader(monkeypatch)
    result = body(obj)._require_feedback("left")
    assert result["controller_target_reached"] is True
    assert result["moving"] is False
    assert result["motors_enabled"] is True and result["fault"] is False
    assert len(result["joint_driver_status"]) == 6


@pytest.mark.parametrize("motor_age", [.0501, .075, .0999])
def test_native_motor_cadence_does_not_inherit_pose_age(monkeypatch, motor_age):
    obj = reader(monkeypatch)
    obj.max_age_s, obj.max_skew_s = .05, .01
    obj.window.latest.update({i: (100.01 - motor_age, motor()) for i in probe.JOINT_DRIVER_IDS})
    gate = body(obj)
    result = gate._require_feedback("left")
    assert result["fault"] is False and result["motors_enabled"] is True
    assert result["motor_feedback_max_age_s"] == .1
    assert result["joint_driver_status"][0]["receive_age_s"] == pytest.approx(motor_age)
    assert result["timing"]["received_monotonic_ns"] == "100000000000"
    assert not gate._controller_blocked.is_set()


def test_native_motor_status_still_expires_after_two_periods(monkeypatch):
    obj = reader(monkeypatch)
    obj.max_age_s, obj.max_skew_s = .05, .01
    obj.window.latest[0x266] = (100.01 - .1001, motor())
    result = obj.read()
    assert result["motors_enabled"] is None and result["fault"] is True
    assert "0x266" in result["joint_driver_status_error"]
    with pytest.raises(DeviceError, match="0x266") as caught:
        body(obj)._require_feedback("left")
    assert caught.value.code == ErrorCode.OBSERVATION_STALE


@pytest.mark.parametrize("problem", ["age", "skew"])
def test_motor_bound_does_not_relax_pose_freshness(monkeypatch, problem):
    obj = reader(monkeypatch)
    obj.max_age_s, obj.max_skew_s = .05, .01
    stamp = 99.95 if problem == "age" else 99.98
    identifiers = probe.FEEDBACK_IDS if problem == "age" else [0x2A2]
    for identifier in identifiers:
        obj.window.latest[identifier] = (stamp, obj.window.latest[identifier][1])
    with pytest.raises(probe.FeedbackUnavailable, match="incomplete, stale or incoherent"):
        obj._read_once()


@pytest.mark.parametrize("code", [0, *[64 | (1 << bit) for bit in (0, 1, 2, 3, 4, 5, 7)]])
@pytest.mark.parametrize("motor_age", [.001, .075])
def test_fault_or_disabled_motor_remains_effective_with_missing_peer(monkeypatch, code, motor_age):
    obj = reader(monkeypatch)
    obj.max_age_s, obj.max_skew_s = .05, .01
    del obj.window.latest[0x261]
    obj.window.latest[0x266] = (100.01 - motor_age, motor(code))
    gate = body(obj)
    with pytest.raises(DeviceError, match="fault or disabled motor"):
        gate._require_feedback("left", wait_for_feedback=True)
    assert not gate._controller_blocked.is_set() and not gate._blocked.is_set()


def test_probe_explicit_age_bound_remains_independent_of_native_default(monkeypatch):
    obj = reader(monkeypatch)
    obj.window.latest[0x266] = (99.95, motor())
    report = obj.window.report(now=100.01, elapsed=1, max_age=.05, max_skew=.01)
    assert report["feedback_complete_and_recent"]
    assert not report["motor_feedback_complete_and_recent"]
    assert report["max_motor_receive_age_s"] == .05


@pytest.mark.parametrize("bit", [0, 1, 2, 3, 4, 5, 7])
def test_motor_fault_blocks_current_request_and_rechecks_on_next_request(monkeypatch, bit):
    obj = reader(monkeypatch)
    obj.window.latest[0x265] = (100., motor(64 | (1 << bit)))
    state = obj.read()
    assert state["controller_fault"] is False and state["fault"] is True
    gate = body(obj)
    with pytest.raises(DeviceError, match="fault or disabled motor") as caught:
        gate._require_feedback("left")
    assert caught.value.code == ErrorCode.PRECONDITION_FAILED
    assert not gate._controller_blocked.is_set() and not gate._blocked.is_set()
    obj.window.latest[0x265] = (100., motor())
    assert gate._require_feedback("left")["motors_enabled"] is True


@pytest.mark.parametrize("status", [(1, 1, 1), (0, 0, 1), (1, 0, 0)])
def test_controller_fault_or_invalid_mode_still_requires_operator_recovery(monkeypatch, status):
    obj = reader(monkeypatch)
    gate = body(obj)
    healthy = obj.window.latest[0x2A1]
    obj.window.latest[0x2A1] = (100., bytes([*status, 0, 0, 0, 0, 0]))
    with pytest.raises(DeviceError, match="operator recovery required"):
        gate._require_feedback("left")
    assert gate._controller_blocked.is_set() and gate._blocked.is_set()
    obj.window.latest[0x2A1] = healthy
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
    with pytest.raises(DeviceError, match=hex(identifier)) as caught:
        gate._require_feedback("left")
    assert caught.value.code == ErrorCode.OBSERVATION_STALE
    assert not gate._controller_blocked.is_set() and not gate._blocked.is_set()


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
        gate._require_feedback("left", wait_for_feedback=True)
    assert not gate._controller_blocked.is_set() and not gate._blocked.is_set()
    obj.window.latest[0x261] = (100., motor())
    assert gate._require_feedback("left", wait_for_feedback=True)["motors_enabled"] is True


def test_startup_does_not_wait_out_an_observed_fault(monkeypatch):
    obj = reader(monkeypatch)
    obj.window.latest[0x261] = (100., motor(65))
    gate = body(obj)
    with pytest.raises(DeviceError, match="fault or disabled motor"):
        gate._require_feedback("left", wait_for_feedback=True)
    assert not gate._controller_blocked.is_set() and not gate._blocked.is_set()
    obj.window.latest[0x261] = (100., motor())
    assert gate._require_feedback("left", wait_for_feedback=True)["motors_enabled"] is True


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
def test_tracking_resume_rechecks_motor_health_on_each_explicit_attempt(monkeypatch, problem):
    obj, gate, writer = recovering_body(monkeypatch)
    if problem == "missing":
        del obj.window.latest[0x261]
    else:
        obj.window.latest[0x261] = (99. if problem == "stale" else 100.,
                                  motor(65 if problem == "fault" else 0 if problem == "disabled" else 64))
    token = gate._resume_stop_id
    with pytest.raises(DeviceError):
        gate._resume_control(["L"], {"stop_id": token}, threading.Event())
    assert not gate._controller_blocked.is_set() and gate._blocked.is_set() and writer._stopped.is_set()
    assert writer.arm.mock_calls == []
    obj.window.latest[0x261] = (100., motor())
    assert gate._require_feedback("left")["motors_enabled"] is True
    assert gate._blocked.is_set() and writer._stopped.is_set()
    with pytest.raises(DeviceError, match="Tracking stop identity"):
        gate._resume_control(["L"], {"stop_id": "different-stop"}, threading.Event())
    result = gate._resume_control(["L"], {"stop_id": token}, threading.Event())
    assert result["resumed"] and result["hardware_command_sent"] is False
    assert not gate._blocked.is_set() and not writer._stopped.is_set()
    assert writer.arm.mock_calls == [call.has_comm_error()]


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


def preflight_gate(monkeypatch):
    obj = reader(monkeypatch)
    gate = body(obj)
    gate.robot = SimpleNamespace(feedback_max_age_s=.1)
    clock = [0.]
    monkeypatch.setattr(arms, "time", SimpleNamespace(
        monotonic=lambda: clock[0], sleep=lambda seconds: clock.__setitem__(0, clock[0] + seconds)))
    return obj, gate, clock


def readiness_gate(monkeypatch):
    obj, gate, clock = preflight_gate(monkeypatch)
    gate.execute = True
    gate._by_device = {"left-device": "left"}
    gate._resume_stop_id = None
    gate._stop_receipt = None
    # Keep native sampling/admission real; omit only state formatting/calibration.
    gate._state_from_feedback = lambda name, data: {"fault": data["fault"]}
    gate.read = lambda device: gate._state_from_feedback("left", obj.read())
    return obj, gate, clock


def test_readiness_uses_one_feedback_snapshot(monkeypatch):
    obj, gate, _ = readiness_gate(monkeypatch)
    healthy = obj.read()
    del obj.window.latest[0x261]
    stale = obj.read()
    obj.read = Mock(side_effect=[healthy, stale])
    assert gate.check("left-device")["readiness"] == "satisfied"
    assert obj.read.call_count == 1
    assert not gate._controller_blocked.is_set() and not gate._blocked.is_set()


def test_readiness_waits_for_initially_stale_motor_feedback(monkeypatch):
    obj, gate, clock = readiness_gate(monkeypatch)
    original = obj.read
    del obj.window.latest[0x261]
    def read():
        if clock[0] >= .02:
            obj.window.latest[0x261] = (100., motor())
        return original()
    obj.read = read
    assert gate.check("left-device")["readiness"] == "satisfied"
    assert .02 <= clock[0] < .1 and not gate._controller_blocked.is_set()


def test_readiness_expiry_is_temporary_not_a_health_latch(monkeypatch):
    obj, gate, clock = readiness_gate(monkeypatch)
    del obj.window.latest[0x261]
    report = gate.check("left-device")
    assert report["readiness"] == "unsatisfied"
    assert "feedback unavailable before dispatch" in report["checks"]["feedback"]["error"]
    assert .1 <= clock[0] < .11
    assert not gate._controller_blocked.is_set() and not gate._blocked.is_set()
    obj.window.latest[0x261] = (100., motor())
    assert gate.check("left-device")["readiness"] == "satisfied"


@pytest.mark.parametrize("code", [0, 65, 66, 68, 72, 80, 96, 192])
@pytest.mark.parametrize("incomplete", [False, True])
def test_readiness_rechecks_motor_status_after_rejecting_current_fault(monkeypatch, code, incomplete):
    obj, gate, clock = readiness_gate(monkeypatch)
    obj.window.latest[0x261] = (100., motor(code))
    if incomplete:
        del obj.window.latest[0x266]
    assert gate.check("left-device")["readiness"] == "unsatisfied"
    assert not gate._controller_blocked.is_set() and not gate._blocked.is_set() and clock[0] == 0
    obj.window.latest.update({i: (100., motor()) for i in probe.JOINT_DRIVER_IDS})
    assert gate.check("left-device")["readiness"] == "satisfied"


@pytest.mark.parametrize("missing", [False, True])
def test_preflight_waits_for_new_motor_data_without_relaxing_age(monkeypatch, missing):
    obj, gate, clock = preflight_gate(monkeypatch)
    obj.window.latest[0x261] = (99., motor())
    if missing:
        del obj.window.latest[0x261]
    attempts = []
    def checkpoint():
        attempts.append(clock[0])
        if clock[0] >= .02:
            obj.window.latest[0x261] = (100., motor())
    data = gate._preflight_feedback(["left"], checkpoint)
    assert len(attempts) > 1 and .02 <= clock[0] < .1
    assert data["left"]["motors_enabled"] is True and data["left"]["fault"] is False
    assert not gate._controller_blocked.is_set() and not gate._blocked.is_set()


def test_preflight_expiry_rejects_without_dispatch_or_latching(monkeypatch):
    obj, gate, clock = preflight_gate(monkeypatch)
    obj.window.latest[0x261] = (99., motor())
    with pytest.raises(DeviceError) as caught:
        gate._preflight_feedback(["left"], lambda: None)
    error = caught.value
    assert str(error.code) == "observation_stale"
    assert error.stage == "preflight" and error.execution_outcome == "none"
    assert .1 <= clock[0] < .11
    assert not gate._controller_blocked.is_set() and not gate._blocked.is_set()
    # A later explicit admission checks new data; the failed operation is not replayed.
    obj.window.latest[0x261] = (100., motor())
    assert gate._preflight_feedback(["left"], lambda: None)["left"]["motors_enabled"]


@pytest.mark.parametrize("code", [0, 65, 66, 68, 72, 80, 96, 192])
@pytest.mark.parametrize("incomplete", [False, True])
def test_preflight_never_waits_out_observed_motor_faults_or_disable(monkeypatch, code, incomplete):
    obj, gate, clock = preflight_gate(monkeypatch)
    obj.window.latest[0x261] = (100., motor(code))
    if incomplete:
        del obj.window.latest[0x266]
    with pytest.raises(DeviceError, match="fault or disabled motor") as caught:
        gate._preflight_feedback(["left"], lambda: None)
    assert caught.value.stage == "preflight" and caught.value.execution_outcome == "none"
    assert clock[0] == 0 and not gate._controller_blocked.is_set() and not gate._blocked.is_set()


def test_preflight_wait_remains_cancellable(monkeypatch):
    obj, gate, clock = preflight_gate(monkeypatch)
    del obj.window.latest[0x261]
    def checkpoint():
        if clock[0] >= .01:
            raise InterruptedError("cancelled")
    with pytest.raises(InterruptedError):
        gate._preflight_feedback(["left"], checkpoint)
    assert clock[0] < .1 and not gate._controller_blocked.is_set()


@pytest.mark.parametrize("after_final_preflight", [False, True], ids=["initial-read", "before-first-write"])
@pytest.mark.parametrize("motor_status", [None, 65, 0], ids=["missing", "fault", "disabled"])
def test_motor_admission_reaches_planner_as_preflight_rejection_without_dispatch(
        monkeypatch, motor_status, after_final_preflight):
    obj, gate, _ = preflight_gate(monkeypatch)

    def fail_motor_feedback():
        if motor_status is None:
            del obj.window.latest[0x261]
        else:
            obj.window.latest[0x261] = (100., motor(motor_status))

    gate.execute = True
    gate.geometry = Mock()
    gate._writers = {"left": Mock()}
    gate._by_device = {"left-device": "left"}
    gate.robot.arms = {"left": SimpleNamespace(device_id="left-device")}
    gate._planning_lock = threading.Lock()
    if after_final_preflight:
        gate.robot.motion_validation = "collision"
        gate.robot.control_frequency_hz = 20.
        gate.robot.stop_timeout_s = .2
        gate._dispatch_lock = threading.Lock()
        gate.tracking_limits = SimpleNamespace(preflight_joint_rad=.1, settle_timeout_s=.3)
        gate.installation = SimpleNamespace(calibration=SimpleNamespace(arms={"left": SimpleNamespace(
            gripper_closed_m=0., gripper_open_m=.08,
            motion_limits=SimpleNamespace(gripper_speed_fraction_s=1.),
        )}))
        gate._tracking_pose = Mock(return_value=[0.] * 6)
        gate._hold_monitors = Mock(return_value={})
        waypoint = {"left": [0.] * 6}
        gate.geometry.plan.return_value = [waypoint, waypoint]
        monkeypatch.setattr(arms, "JointTrajectory", Mock(return_value=SimpleNamespace(
            duration=.2, at=lambda _: waypoint,
        )))
        # The measured-start check follows both admission reads but precedes the first write.
        gate.geometry.check.side_effect = lambda *args, **kwargs: fail_motor_feedback()
    else:
        fail_motor_feedback()
    gate._stop_all = Mock()

    with pytest.raises(DeviceError) as caught:
        gate.invoke(["left-device"], "move_eef_group", {
            "max_duration_s": 5., "segment_m": .04, "max_segments": 1,
            "targets": {"left-device": {"hold_joints": [0.] * 6, "gripper_opening": 0.}}},
            cancel=threading.Event(), progress=lambda _: None)
    assert gate.geometry.check.called is after_final_preflight
    assert caught.value.stage == "preflight" and caught.value.execution_outcome == "none"
    assert not gate._writers["left"].mock_calls and not gate._stop_all.mock_calls
    assert not gate._controller_blocked.is_set() and not gate._blocked.is_set()
    operation = {"operation_id": "op-preflight", "state": "failed",
        "execution_outcome": caught.value.execution_outcome, "error": caught.value.to_dict()}
    control = object.__new__(Control)
    control.config = SimpleNamespace(rpc_timeout_s=1.)
    control.client = Mock()
    control.client.call.return_value = operation
    control.require = lambda: None
    control.action_deadline = lambda: 101.
    control.record = Mock()
    with pytest.raises(PreflightBlocked) as rejected:
        control.wait_operations(["op-preflight"])
    assert rejected.value.operations == {"op-preflight": operation}
    # Receipt collection cannot invoke, replay or stop a non-executed command.
    assert [entry.args[0] for entry in control.client.call.call_args_list] == ["get_operation"]

    adapter = Adapter.__new__(Adapter)
    adapter.control, adapter.config = control, control.config
    adapter.steps, adapter._commands = 0, {}
    adapter._measured_commands = Mock()
    adapter._fresh_state = Mock(return_value=EnvironmentState(
        arms={"left": ArmState(control_pose={"position": [0., 0., 0.], "quaternion": [1., 0., 0., 0.]},
                               gripper=0., gripper_command=0., metadata={"moving": False})},
        state_version=0, native_steps=0,
    ))
    control.begin_action, control.end_action, control.stop = Mock(), Mock(), Mock()
    receipt = adapter._execute_body(lambda: control.wait_operations(["op-preflight"]), {})
    assert not receipt.accepted and receipt.execution_outcome == "none" and receipt.stop_confirmed
    assert receipt.diagnostics["reason"] == ("command_limit" if motor_status is None else "motor_health")
    assert adapter.steps == 0
    control.stop.assert_not_called()

    # A fault reported during execution or with an unverified outcome still
    # goes through the group interruption path.
    for error_fields in ({"stage": "execution"}, {"execution_outcome": "unknown"},
                         {"code": "precondition_failed", "details": {}}):
        error = {**operation["error"], **error_fields}
        control.client.call.return_value = {**operation, "error": error}
        with pytest.raises(OperationInterrupted):
            control.wait_operations(["op-preflight"])
