# Piper-X operator and evaluation handoff

Operator procedures were introduced in `3b06905`. Feature discovery and the Python
source fingerprint identify a build because the package version is still `0.2.0`.

## Ownership and discovery

UNI owns bounded native execution, joint and geometry limits, peer-arm holds,
tracking, measured arrival, cancellation, stop evidence and command receipts.
The evaluation application owns station reset profiles, their hashes, operator
confirmation, physical acceptance, scheduling and evaluation results.

Call Body `describe` for every configured arm. In execute mode, each arm exposes
`move_joints_group`, `set_gripper_group`, `joint_zero` and `resume_control` in
`procedures`. Check the published schemas and permissions before submitting work.
Read `get_health`, `check` and `read_state` for occupancy, quarantine, native
admission, freshness and faults. A published procedure alone does not establish
readiness. Body protocol remains `2.0`.

Native requests use Body device IDs. The operator CLI accepts configured arm
names for `home`, `joint-zero` and `gripper`. It resolves them through the
installation. All motion requests acquire and invoke the entire configured arm
group, including arms omitted from the selected targets. Unselected arms hold
their measured joints and receive no new gripper command.

## Native procedures

| Procedure | Required payload | Permission | Selected gripper behavior |
|---|---|---|---|
| `move_joints_group` | `targets` mapping device IDs to six `joints_rad` | `operate` | Preserved unless `gripper_opening` is supplied |
| `set_gripper_group` | `openings` mapping device IDs to normalized openings | `operate` | Explicit measured opening target |
| `joint_zero` | Distinct nonempty `arms` list of device IDs | `lifecycle` | Opens to `1.0` while moving to six zero joints |

Openings are in `[0, 1]`. Zero is closed and one is calibrated full open.
Joint values are radians in the configured native joint order. The operator
`home` command uses `move_joints_group` with six zero joints and preserves the
gripper. Station-specific reset targets are supplied through `reset`.

Every procedure accepts the following optional fields.

| Field | Contract |
|---|---|
| `duration_s` | Requested minimum duration, default `0.2`, range `0.1` through `1500` seconds |
| `max_duration_s` | Whole-operation budget, default `60.0`, range `0.1` through `1500` seconds |
| `start_joint_intervals` | Mapping covering every arm, each with six inclusive `[lower, upper]` intervals |
| `joint_tolerance_rad` | Positive settling tolerance up to `0.2`, bounded by the commissioned native tolerance |
| `gripper_tolerance` | Positive normalized tolerance below `0.5`, bounded by the commissioned native tolerance |
| `request_context` | Audit metadata containing `profile_id` and lowercase 64-character `profile_sha256` |

`duration_s` must fit inside `max_duration_s`. Native trajectory timing may
increase the duration for commissioned velocity and acceleration limits.
Preflight requires a stationary, fresh, fault-free complete group, valid
calibrated gripper feedback, valid start envelopes and a checked joint trajectory.
The trajectory must fit the budget with settling and stopping reserves.
An over-budget operator request is rejected in preflight. Runtime interruption
can produce a partial outcome.

## All-arm home timing

`move_joints_group` selects the FK timing clock when the request explicitly
targets zero on all six joints of every configured arm (within 1e-9 rad).
This covers the operator CLI's all-arm `home` and the evaluator's built-in
home. Cartesian Body requests with a flange or commissioned grasp-site
reference also use FK timing. Partial and nonzero joint-group moves, gripper
procedures and `joint_zero` use the original serial-chain timing.
Permissions, the joint path, peer holds, gripper preservation, trajectory
preflight, measured connection checks, tracking and stop handling still apply.

In `command_limits` mode, each arm calibration can set
`home_feedback_tolerances_rad` to six values in native joint order, from zero
through 3 degrees expressed in radians. The default is six zeros. The allowance
applies to measured feedback during preflight, motion and arrival of the
all-arm home request. Every commanded target must satisfy the commissioned
joint limits. Measured arrival must also satisfy the usual joint target
tolerance and settling checks. Collision mode keeps strict bounds throughout.

When upgrading an installation that relied on the earlier fixed allowances,
commission any required tolerances and update the calibration hash before
enabling them. Evaluator clients should read each arm's calibrated tolerances
for the home feedback bounds and apply the separate joint target tolerance to
verify arrival. Use the reset plan ID for request tracing.

The evaluation budget uses the same native entry point as execution.

```python
trajectory = JointTrajectory(path, geometry, minimum_duration, fk_timing=True)
motion_duration_s = trajectory.duration
```

The existing three positional arguments retain legacy timing. Both clocks use
`at(fraction)` for a fraction of physical trajectory time and
`at_parameter(parameter)` for the unchanged joint curve. The new clock retains
rest-to-rest endpoints and varies progress to follow the available local limits.
It uses the calibrated flange and TCP derivatives, including joint offsets,
to enforce their translational speed and acceleration, orientation speed,
joint speed and per-control-period step limits. Limits remain commissioned
installation values. A flange constraint can require TCP speed below its cap.

The optional robot setting `native_speed_percent` explicitly applies the
firmware's movement-speed percentage to both arms at Body startup. Omission
preserves the existing controller setting and configuration fingerprint.
Commission this value together with the shared trajectory limits: a retained
low firmware percentage can prevent the robot from following an otherwise
valid trajectory. Reset and episode motion use the same value and limits.
Startup requires fresh stationary feedback, a reached controller target and
existing CAN joint mode. It sends no joint/gripper targets, restores the already
observed J mode after the SDK speed setter, and verifies stationary feedback.
Health reports the requested percentage and a null readback because firmware
does not expose a percentage acknowledgement. Startup refuses motion admission
if configuration or verification fails. This does not change motor limits,
gains, enable state, zero calibration, tracking tolerances or stop handling.

The local clock proposal is independently certified over continuous intervals.
Joint polynomial extrema and quintic derivative bounds give `B1`, `B2` and `B3`,
the sums of absolute joint derivative bounds. For an enclosing serial-chain
radius `R`, the spatial jerk bound is
`R * (B3 + 3*B1*B2 + B1**3)`. For the strictly positive clock derivative
`g = dt/du`, velocity is `p_u/g` and acceleration is
`p_uu/g**2 - p_u*g_prime/g**3`. Analytic clock bounds and Taylor remainders
enclose those quantities between proof points. Both one-sided joint polynomials
are included at spline knots. Sampling alone does not admit a trajectory.

Adaptive refinement aims for a 0.5 percent enclosure gap and stops at 4096 proof
intervals. A remaining conservative enclosure is retained when that budget is
reached. Preflight cancellation and the existing planning deadline also apply.
The FK-timed result includes `trajectory_timing` with method `fk_interval_clock`, proof
interval count, enclosure gap and per-arm bounds for joint speed, flange/TCP
speed and acceleration, and orientation speed. This certifies the commanded
reference. Fresh measured arrival and physical acceptance remain separate facts.

## Evaluation reset request

Resolve a station-owned profile to this concrete `move_joints_group` payload.
Replace the example device IDs and all numbers with the commissioned profile.

```json
{
  "targets": {
    "left_device": {
      "joints_rad": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
      "gripper_opening": 1.0
    }
  },
  "duration_s": 2.0,
  "max_duration_s": 30.0,
  "start_joint_intervals": {
    "left_device": [[-0.1, 0.1], [-0.1, 0.1], [-0.1, 0.1], [-0.1, 0.1], [-0.1, 0.1], [-0.1, 0.1]],
    "right_device": [[-0.1, 0.1], [-0.1, 0.1], [-0.1, 0.1], [-0.1, 0.1], [-0.1, 0.1], [-0.1, 0.1]]
  },
  "joint_tolerance_rad": 0.02,
  "gripper_tolerance": 0.02,
  "request_context": {
    "profile_id": "station-ready",
    "profile_sha256": "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa"
  }
}
```

Profile identity is echoed in the native result. The evaluator verifies its own
catalogue, confirmation and acceptance record. UNI exposes concrete primitives.
The previous `operator_reset(profile_id, profile_sha256)` endpoint,
`metadata.operator_reset_profiles` catalogue and `reset_verified` receipt field
must be migrated in `piper_eval/body.py` and its callers. Replace the draft
external native-reset driver kit with calls to the discovered native procedures.
The evaluator continues to own profile storage and task acceptance.

## Receipts and stopping

Use one persistent request key per exact command and save it before submission.
After a missing response, query `lookup_request` using that key. Verify the
returned request key, procedure and Body intent fingerprint before consuming the
operation. A key reused with different arguments returns `idempotency_conflict`.
Read-only reconciliation never submits another physical command.

Poll the original operation ID to terminal state. Success requires a successful
terminal operation and both `result.requested_targets_reached` and
`result.joint_arrival_verified`. Results include `motion_kind`, `path_reference`,
`arrival`, `hold_reports`, command trace and optional `request_context`.
For explicitly requested openings, verify
`result.arrival[configured_arm_name].gripper_target_verified` for each selected
gripper and retain its measured opening, target and tolerance.

The CLI receipt separately records `accepted`, `execution_outcome`,
`stop_confirmed` and `control_released`. Acceptance also requires confirmed
stopping and successful release. Persist the complete receipt and its adjacent
`body-journal.jsonl`. SIGINT and SIGTERM request the independent stop path.
Known stopped interruptions retain partial evidence. Unknown sends or failed
holds retain uncertainty and quarantine.

Preserve the Body state directory across deployments. Operation journals,
acknowledgements and quarantine recovery belong to the same Body identity.
Tracking-stop recovery requires the evidenced `stop_id` and `resume_control`
under a new lease. Explicit stop and uncertain transmission continue to block
native admission according to the native controller lifecycle.

## Operator CLI

All commands use the same installed integration entry point.

```bash
python -m uni_robot_agent.integrations.piper_x operator --deployment deployment.json status
python -m uni_robot_agent.integrations.piper_x operator --deployment deployment.json identity
python -m uni_robot_agent.integrations.piper_x operator --deployment deployment.json camera-inventory
python -m uni_robot_agent.integrations.piper_x operator --deployment deployment.json can-inspect
python -m uni_robot_agent.integrations.piper_x operator --deployment deployment.json lookup --request-key ORIGINAL_KEY
python -m uni_robot_agent.integrations.piper_x operator --deployment deployment.json home left --yes
python -m uni_robot_agent.integrations.piper_x operator --deployment deployment.json joint-zero left --yes
python -m uni_robot_agent.integrations.piper_x operator --deployment deployment.json gripper left --opening 1 --yes
python -m uni_robot_agent.integrations.piper_x operator --deployment deployment.json reset --request reset.json --request-sha256 CANONICAL_SHA256 --yes
python -m uni_robot_agent.integrations.piper_x operator --deployment deployment.json ack --operation-id ORIGINAL_OPERATION_ID --operator OPERATOR --note 'Recorded physical inspection' --admin-token-env ADMIN_TOKEN_ENV
```

Place optional `--output-dir` before the subcommand. Each physical action creates
a unique command directory below it. `--request-key` and `--lease-key` allow
external callers to persist original identities. The reset hash is
`config.digest(json.loads(file_contents))`, the SHA-256 of canonical sorted JSON
with compact separators. Hash the supplied request before default expansion.

Read-only commands require `observe`. Motion requires `operate`, `joint_zero`
requires `lifecycle`, and acknowledgement requires `admin`.
`ack` requires the original quarantined terminal unknown operations, an operator
identity and a nonempty inspection note. It checks seven advancing, fresh,
stationary, fault-free samples and unchanged Body epoch and quarantine.
Guarded Body acknowledgement accepts `expected_backend_epoch`,
`expected_quarantine` and `max_feedback_age_s`, and rechecks idle ownership and
controller feedback atomically against acquisition. The human record is written
before acknowledgement. Native stop latches remain part of the separate native
recovery lifecycle. The receipt reports `native_recovery_required`.

## Validation and remaining acceptance

The baseline passed 93 local Piper-X CPU tests and eight tool-composition
checks. HTTP fixtures and fake SDKs cover coordinated motion, gripper feedback,
limits, arrival failure, exclusion, cancellation, unknown sends, acknowledgement,
lost responses, conflicting keys and mismatched receipts. Tests remain local
under the repository's ignored `tests/` policy.

Commissioned hardware acceptance still covers both arms and grippers, loaded
clearance, start envelopes, velocity and force settings, calibrated feedback,
arrival tolerances, cancellation, independent stop behavior, permission scope,
quarantine handling and deliberate native recovery. Software deployment and
read-only connectivity checks do not establish physical reset acceptance.

Gripper calibration, doctor and controller lifecycle operations belong to the
next stage. Teaching, continuous control, depth completion, Fleet and offline
collection remain demand-driven extensions.
