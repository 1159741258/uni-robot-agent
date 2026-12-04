"""Operator inspection, coordinated manual motion and acknowledgement for Piper-X."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import signal
import sys
import threading
import time
import uuid

import numpy as np

from uni_robot_agent.artifacts.run import write_json_atomic
from .config import Installation, digest
from .environment.control import BodyClient, Control, confirm_unowned_idle, verify_invoke_receipt
from .environment.native_compat import verify
from .body.core.contract import TERMINAL_STATES
from .body.core.timing import host_clock_id
from .hardware.operator_motion import parse_request


class OperatorError(RuntimeError):
    pass


def status(installation: Installation, *, client_factory=BodyClient) -> dict:
    """Read each configured Body independently, including unavailable services."""
    config = installation.environment(execute=False)
    report = {"robot_id": installation.robot.robot_id, "audit": installation.audit(), "bodies": {}, "ready": True}
    for kind, spec, devices in (("arms", config.arms_body, config.arms), ("cameras", config.cameras_body, config.cameras)):
        if not devices:
            report["bodies"][kind] = {"configured": False, "available": True}
            continue
        client = client_factory(spec, timeout_s=config.rpc_timeout_s)
        try:
            ids = [d.device_id for d in devices.values()]
            health = client.call("get_health")
            description = client.call("describe", {"device_ids": ids}) if ids else client.call("describe")
            checks = client.call("check", {"device_ids": ids})["devices"] if ids else {}
            found = {d["device_id"]: d for d in description["devices"]}
            differences = []
            if health.get("body_id") != spec.body_id or description.get("body_id") != spec.body_id:
                differences.append("body_id")
            if set(found) != set(ids):
                differences.append("device_ids")
            for name, expected in devices.items():
                metadata = found.get(expected.device_id, {}).get("metadata", {})
                if any(metadata.get(k) != value for k, value in expected.expected_metadata.items()):
                    differences.append(f"{name}.identity")
                if kind == "arms" and metadata.get("joint_limits_rad") != {"lower": expected.joint_lower, "upper": expected.joint_upper}:
                    differences.append(f"{name}.joint_limits")
            available = (health.get("ok") is True and not differences and not health.get("leases")
                and not health.get("active_operations") and not health.get("open_streams") and not health.get("quarantined")
                and all(c.get("readiness") == "satisfied" for c in checks.values()))
            report["bodies"][kind] = {"online": True, "available": available, "health": health,
                "devices": found, "checks": checks, "identity_differences": differences}
            if kind == "arms":
                report["motion_enabled"] = all(c.get("motion_enabled") is True for c in checks.values())
            report["ready"] = report["ready"] and available
        except Exception as error:
            report["bodies"][kind] = {"online": False, "available": False, "error": str(error)}
            report["ready"] = False
        finally:
            client.close()
    return report


def _quiet(client, config) -> dict:
    health = client.call("get_health")
    if health.get("body_id") != config.arms_body.body_id or any(
            health.get(key) != 0 for key in ("leases", "active_operations", "open_streams")):
        raise OperatorError("Arm Body identity or idle ownership/work state is unverified")
    return health


def operate(installation: Installation, procedure: str, params: dict, directory: Path, *,
            client=None, cancel=None, request_key=None, lease_key=None) -> dict:
    """Submit once and reconcile the original operation through Control's journal."""
    installation.require_motion()
    request = parse_request(procedure, params)
    config = installation.environment(execute=False)
    config = config.model_copy(update={"action_timeout_s": request.max_duration_s + config.rpc_timeout_s + config.stop_timeout_s})
    directory.mkdir(parents=True, exist_ok=False)
    receipt = {"procedure": procedure, "params": request.model_dump(mode="json", exclude_none=True),
        "request_key": request_key or uuid.uuid4().hex, "lease_key": lease_key or uuid.uuid4().hex,
        "accepted": False, "operation": None, "execution_outcome": "none", "invoke_attempted": False,
        "stop_confirmed": False, "control_released": False}
    receipt_path = directory / "receipt.json"
    write_json_atomic(receipt_path, receipt)
    own = client is None
    client = client or BodyClient(config.arms_body, timeout_s=config.rpc_timeout_s)
    cancel = cancel or threading.Event()
    done = threading.Event()
    control = None
    watcher = None
    try:
        verify(client, config)
        confirm_unowned_idle(config, client)
        control = Control(client, [a.device_id for a in config.arms.values()], config, directory / "body-journal.jsonl")
        if cancel.is_set():
            raise OperatorError("Operator action cancelled before acquisition")
        control.acquire(request_key=receipt["lease_key"])
        receipt["control_id"] = control.control_id
        write_json_atomic(receipt_path, receipt)
        def watch_cancel():
            while not done.wait(.02):
                if cancel.is_set():
                    control.stop("operator_cancelled")
                    return
        watcher = threading.Thread(target=watch_cancel, daemon=True, name="operator-cancel")
        watcher.start()
        control.begin_action()
        receipt.update(invoke_attempted=True, execution_outcome="unknown")
        write_json_atomic(receipt_path, receipt)
        operation_id = control.invoke_group([a.device_id for a in config.arms.values()], procedure,
            receipt["params"], request_key=receipt["request_key"])
        receipt["operation_id"] = operation_id
        write_json_atomic(receipt_path, receipt)
        operations = control.wait_operations([operation_id])
        receipt["operation"] = operations[operation_id]
        native = receipt["operation"].get("result") or {}
        receipt["accepted"] = native.get("requested_targets_reached") is True and native.get("joint_arrival_verified") is True
        control.end_action()
    except (Exception, KeyboardInterrupt) as error:
        receipt["error"] = str(error) or type(error).__name__
        receipt["operations"] = getattr(error, "operations", {})
    finally:
        try:
            if control is not None:
                receipt["control_id"] = control.control_id
                stop = control.stop("operator_finished")
                receipt["stop"] = stop
                receipt["stop_confirmed"] = stop.get("status") == "confirmed_idle"
                receipt["control_released"] = stop.get("status") in {"confirmed_idle", "not_required"} and not stop.get("release_error")
                control.close()
            else:
                receipt["control_released"] = True
        except Exception as error:
            receipt["cleanup_error"] = str(error)
        finally:
            done.set()
            if watcher is not None:
                watcher.join(timeout=config.stop_timeout_s + config.rpc_timeout_s + 1.)
            if receipt["invoke_attempted"]:
                try:
                    found = client.call("lookup_request", {"request_key": receipt["request_key"]})
                    if found.get("found"):
                        verify_invoke_receipt(found["result"], request_key=receipt["request_key"],
                            device_ids=[a.device_id for a in config.arms.values()],
                            procedure=procedure, params=receipt["params"])
                        receipt["operation"] = found["result"]
                        receipt["operation_id"] = found["result"].get("operation_id")
                        receipt["execution_outcome"] = found["result"].get("execution_outcome", "unknown")
                except Exception as error:
                    receipt["reconciliation_error"] = str(error)
                    receipt["accepted"] = False
            if own:
                client.close()
            receipt["accepted"] = (receipt["accepted"] and receipt["stop_confirmed"]
                                   and receipt["control_released"] and not cancel.is_set())
            write_json_atomic(receipt_path, receipt)
    return receipt


def _next_ack_sample(client, config, ids, boundary, previous):
    """Wait briefly for advancing feedback from every arm in the quiet group."""
    deadline = time.monotonic() + config.max_age_s
    clock = host_clock_id()
    request = {"device_ids": ids, "freshness": {"max_age_s": config.max_age_s, "on_stale": "error"}}
    while (remaining := deadline - time.monotonic()) > 0:
        readings = client.call("read_state", request, timeout_s=min(remaining, config.rpc_timeout_s))["devices"]
        if set(readings) != set(ids):
            raise OperatorError("Missing arm feedback during acknowledgement")
        now = time.monotonic_ns()
        snapshot = {}
        for device, reading in readings.items():
            timing = reading.get("timing") or {}
            stamp = int(timing.get("received_monotonic_ns", 0))
            joints = np.asarray(reading.get("signals", {}).get("joint_position_rad"), dtype=float)
            if (reading.get("freshness") != "fresh" or reading.get("fault") or reading.get("error")
                    or reading.get("moving") is not False or not 0 < stamp <= now + 1_000_000
                    or not clock or timing.get("clock_id") != clock
                    or joints.shape != (6,) or not np.isfinite(joints).all()):
                raise OperatorError("Fresh advancing stationary fault-free feedback is required")
            snapshot[device] = (stamp, joints, timing)
        if all(stamp > max(boundary, previous.get(device, 0)) for device, (stamp, _, _) in snapshot.items()):
            return snapshot
        time.sleep(min(.01, max(0., deadline - time.monotonic())))
    raise OperatorError("Timed out waiting for fresh advancing arm feedback during acknowledgement")


def acknowledge(installation: Installation, operation_ids: list[str], operator: str, note: str,
                directory: Path, *, client=None, admin_token_env=None, interval_s=.1) -> dict:
    """Verify a quiet all-arm group and record acknowledgement of original unknown operations."""
    if not operation_ids or not operator.strip() or not note.strip():
        raise OperatorError("Original operation IDs, operator identity and a verification note are required")
    config = installation.environment(execute=False)
    own = client is None
    spec = config.arms_body.model_copy(update={"token_env": admin_token_env}) if admin_token_env else config.arms_body
    client = client or BodyClient(spec, timeout_s=config.rpc_timeout_s)
    directory.mkdir(parents=True, exist_ok=False)
    record = {"operation_ids": sorted(set(operation_ids)), "operator": operator, "note": note, "acknowledged": False}
    ids = [a.device_id for a in config.arms.values()]
    try:
        initial_health = _quiet(client, config)
        verify(client, config, verify_readiness=False)
        originals = {op: client.call("get_operation", {"operation_id": op}) for op in record["operation_ids"]}
        for op in originals.values():
            if (op.get("state") not in TERMINAL_STATES or op.get("execution_outcome") != "unknown"
                    or not set(op.get("device_ids", [])) <= set(ids)):
                raise OperatorError("Acknowledgement requires an original terminal unknown operation in this arm Body")
        quarantine = initial_health.get("quarantined", {})
        if any(not any(op in quarantine.get(device, []) for device in ids) for op in originals):
            raise OperatorError("A named operation is absent from the current quarantine")
        boundary = time.monotonic_ns()
        first, previous = {}, {}
        samples = []
        for index in range(7):
            _quiet(client, config)
            snapshot = {}
            for device, (stamp, joints, timing) in _next_ack_sample(client, config, ids, boundary, previous).items():
                first.setdefault(device, joints.copy())
                if float(np.max(np.abs(joints-first[device]))) > .005:
                    raise OperatorError("Joint feedback changed during manual verification")
                previous[device] = stamp
                snapshot[device] = {"joints_rad": joints.tolist(), "timing": timing}
            checks = client.call("check", {"device_ids": ids})["devices"]
            if set(checks) != set(ids) or any(c.get("checks", {}).get("feedback", {}).get("state") != "pass" or
                   c.get("checks", {}).get("controller", {}).get("state") != "pass" for c in checks.values()):
                raise OperatorError("Native feedback/controller checks failed")
            samples.append(snapshot)
            if index < 6:
                time.sleep(interval_s)
        final = _quiet(client, config)
        if final.get("backend_epoch") != initial_health.get("backend_epoch") or final.get("quarantined") != quarantine:
            raise OperatorError("Body epoch or quarantine changed during verification")
        record.update(body_id=config.arms_body.body_id, backend_epoch=final["backend_epoch"],
                      original_operations=originals, samples=samples)
        write_json_atomic(directory / "acknowledgement.json", record)
        result = client.call("acknowledge", {"device_ids": ids, "operation_ids": record["operation_ids"],
            "note": json.dumps({"operator": operator, "note": note, "verification": "seven_fresh_stable_samples"}),
            "expected_backend_epoch": final["backend_epoch"],
            "expected_quarantine": {d: sorted(quarantine.get(d, [])) for d in ids},
            "max_feedback_age_s": config.max_age_s})
        record.update(native_recovery_required=True, acknowledged=set(result.get("acknowledged_operation_ids", [])) == set(record["operation_ids"]), result=result)
    except Exception as error:
        record["error"] = str(error)
    finally:
        write_json_atomic(directory / "acknowledgement.json", record)
        if own:
            client.close()
    return record


def build_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--deployment", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path)
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("status")
    commands.add_parser("identity")
    commands.add_parser("camera-inventory")
    commands.add_parser("can-inspect")
    lookup = commands.add_parser("lookup")
    lookup.add_argument("--request-key", required=True)
    for name in ("home", "joint-zero", "gripper", "reset"):
        sub = commands.add_parser(name)
        sub.add_argument("--yes", action="store_true")
        sub.add_argument("--request-key")
        sub.add_argument("--lease-key")
        if name == "reset":
            sub.add_argument("--request", type=Path, required=True)
            sub.add_argument("--request-sha256", required=True)
        else:
            sub.add_argument("arms", nargs="+", help="Configured arm names")
            sub.add_argument("--max-duration-s", type=float, default=60.)
            if name == "gripper":
                sub.add_argument("--opening", type=float, choices=(0., 1.), required=True)
    ack = commands.add_parser("ack")
    ack.add_argument("--operation-id", action="append", required=True)
    ack.add_argument("--operator", required=True)
    ack.add_argument("--note", required=True)
    ack.add_argument("--admin-token-env", required=True)
    return parser


def main(argv=None):
    args = build_parser().parse_args(argv)
    cancel = threading.Event()
    handlers = {}
    try:
        installation = Installation(args.deployment)
        if args.command in {"status", "identity"}:
            result = status(installation)
        elif args.command == "camera-inventory":
            from .hardware.camera_identity import inventory
            result = inventory()
        elif args.command == "can-inspect":
            from .environment.inspect import inspect
            result = {a.binding: inspect(installation.host.arms[a.binding].interface) for a in installation.robot.arms.values()}
        elif args.command == "lookup":
            config = installation.environment(execute=False)
            client = BodyClient(config.arms_body, timeout_s=config.rpc_timeout_s)
            try:
                result = client.call("lookup_request", {"request_key": args.request_key})
            finally:
                client.close()
        else:
            directory = (args.output_dir or installation.host.state_dir / "operator") / f"{args.command}-{uuid.uuid4().hex}"
            if args.command == "ack":
                result = acknowledge(installation, args.operation_id, args.operator, args.note, directory,
                                     admin_token_env=args.admin_token_env)
            else:
                if not args.yes:
                    raise OperatorError("Pass --yes after checking the commissioned path and securing held objects")
                if args.command == "reset":
                    params = json.loads(args.request.read_text())
                    if digest(params) != args.request_sha256:
                        raise OperatorError("Concrete reset request changed after confirmation")
                    procedure = "move_joints_group"
                else:
                    if len(set(args.arms)) != len(args.arms) or set(args.arms) - set(installation.robot.arms):
                        raise OperatorError("Select distinct configured arm names")
                    devices = [installation.robot.arms[name].device_id for name in args.arms]
                    params = {"max_duration_s": args.max_duration_s}
                    if args.command == "home":
                        procedure = "move_joints_group"
                        params["targets"] = {device: {"joints_rad": [0.]*6} for device in devices}
                    elif args.command == "joint-zero":
                        procedure = "joint_zero"
                        params["arms"] = devices
                    else:
                        procedure = "set_gripper_group"
                        params["openings"] = dict.fromkeys(devices, args.opening)
                if threading.current_thread() is threading.main_thread():
                    handlers = {sig: signal.signal(sig, lambda *_: cancel.set()) for sig in (signal.SIGINT, signal.SIGTERM)}
                result = operate(installation, procedure, params, directory, cancel=cancel,
                                 request_key=args.request_key, lease_key=args.lease_key)
                result["receipt_path"] = str(directory / "receipt.json")
        print(json.dumps(result, indent=2, default=str))
        return 0 if result.get("accepted", result.get("acknowledged", result.get("ready", True))) else 1
    except Exception as error:
        print(json.dumps({"error": str(error)}, default=str), file=sys.stderr)
        return 1
    finally:
        for sig, handler in handlers.items():
            signal.signal(sig, handler)


if __name__ == "__main__":
    raise SystemExit(main())
