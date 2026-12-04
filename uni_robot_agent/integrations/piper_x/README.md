# Piper-X

Piper-X connects CAN arms and RealSense cameras to UNI's shared Direct and Clean tools.
The environment follows the mainline ARX ONE lifecycle and `wholepath` contract.
All Piper-specific code is in this directory; shared tool schemas, planner
adapters and providers are unchanged.

## Runtime layout

- `body/`: Body 2.0 leases, receipts, authentication and native hosting.
- `hardware/`: passive CAN feedback, pinned SDK writes, group path planning,
  geometry checks and RGB-D acquisition.
- `environment/`: state, image-time wrist geometry, native command translation
  and lifecycle stopping.
- `config.py` and `templates/`: explicit model, host, robot and calibration inputs.
- `session.py`: identity validation and shared tool composition. Physical
  episodes are not automatically retried and outcomes are assessed externally.

Native libraries load only in native runtime paths. CLI help and offline
validation do not open CAN or USB. The driver targets Linux SocketCAN; it does
not enable motors, change modes, reset faults or configure interfaces automatically.

## Installation and configuration

Install matching main and runtime distributions in separate environments. The
main package runs the official planner CLI; the runtime hosts Body and the
environment. Both distributions provide the `piper_x` extra. For source
development, use `pip install -e '.[piper_x]'`. Install the commissioned pyAgxArm
SDK separately in the native environment; its version and driver source hash
must match the model manifest.

Copy `templates/` to an installation-owned directory. Placeholders are incomplete
and grant no motion clearance. Supply:

1. `model.json`: six joints in CAN motor order, pinned URDF/collision assets,
   firmware/SDK identity, physical limits and gripper range.
2. `host.json`: CAN USB identity/channel, camera SDK serials and stream profiles,
   Body instances, token environment names and private paths.
3. `robot.json`: named arm roles, camera bindings, motion profiles, feedback
   bounds and a hash-pinned calibration file.
4. `calibration.json`: base transforms, flange-to-grasp transform, optical
   extrinsics, gripper calibration, table geometry and commissioning evidence
   bound to the selected hardware and capture settings.

TCP is a full transform, not an offset silently added by a tool. Where the
installed tool's TCP is flange +z 0.1425 m, record it in `T_flange_from_grasp`
with the actual orientation. Optical frames are calibrated independently.
Calibration acquisition and measured station files are external to this source.

An arm may declare six `kinematic_joint_offsets_rad` values in its calibration.
They default to zero. Model angles are native measured/controller angles plus
these offsets; reported joints, transmitted targets and native joint limits
remain in controller coordinates. This is software kinematic calibration, not
a firmware zero reset. FK, IK, link collision transforms and image-time wrist
poses use the same per-arm model. The other arm's model is unaffected.

IK accepts an initial seed within 1 mm position and 0.02 rad orientation error.
Otherwise it runs bounded optimization and accepts a final position residual
up to 2 mm with the same orientation threshold. This can admit targets previously
rejected between 1 and 2 mm. Path and measured-arrival checks still apply.

With a nonzero correction, Body EEF feedback, tracking and Cartesian arrival use
`FK_corrected(q) @ inverse(FK_nominal(q)) @ native_flange`. This preserves the
native pose residual while applying the calibrated geometry. Unmodified native
pose signals remain available as `native_eef_position_m` and `native_eef_rpy_rad`.
Zero-offset installations retain their previous EEF values. Read-only mode loads
only the lightweight FK model for corrected arms, never a motion writer or
collision runtime.

Changing this model requires matching hand-eye/base calibration and fresh
independent validation, then updating the calibration file hash and preparing a
new environment. Do not install a corrected camera extrinsic with an uncorrected
robot model. Offsets alone do not satisfy any station acceptance check.

Public wrist camera names are `<arm-name>_wrist_<configured-camera-name>`.
Scene names are retained. Shared tools can then select the acting arm's wrist
views while the adapter preserves device identities and parent-frame calibration.
Arm names must not be substrings of each other; ambiguous names are rejected.

RGB-D packets with exactly zero Brown or inverse-Brown distortion coefficients
already have pinhole geometry. The observation adapter preserves their pixels
directly without allocating identity rectification maps. Nonzero distortion
and all source-time freshness checks retain their normal processing.

Camera resolution and frame rate are installation settings in `host.json`, not
planner-side image resizing. The driver reads intrinsics from the active color
profile and aligns depth to that profile. When changing capture settings, update
the calibration capture identity and file hash, then prepare the environment
again. Do not scale a previous intrinsic matrix by the image-size ratio: a
different sensor profile may change the field of view. Retain extrinsics only
while the physical camera mounting is unchanged and recheck alignment.

Validate and generate host configuration without hardware access:

```bash
python -m uni_robot_agent.integrations.piper_x validate --deployment /path/to/deployment.json
python -m uni_robot_agent.integrations.piper_x host-config \
  --deployment /path/to/deployment.json --output /path/to/host.resolved.json
```

These default to observation-only arms. After commissioning, add `--execute`
to both commands to validate and prepare physical execution. Keep credential
values in a private token file and environment. The host token file maps tokens
to Body principals; configured environment variables select those tokens.
An optional principal `device_ids` set limits both reads and physical actions.
Omitting the scope permits all devices; an empty set permits none. Device-scoped
queries exclude records spanning unauthorized devices, even for credentials
sharing a principal name. An `estop` without an explicit device selection acts
only on that credential's allowed devices. Native aggregate health details are
omitted for device-scoped credentials.

## Start an episode

Run each Body in its own native-runtime terminal; these instance names match
the templates:

```bash
python -m uni_robot_agent.integrations.piper_x.body.host.cli body \
  --config /path/to/host.resolved.json --instance arms
python -m uni_robot_agent.integrations.piper_x.body.host.cli body \
  --config /path/to/host.resolved.json --instance cameras
```

Start an environment with a new run ID and output directory:

```bash
python -m uni_robot_agent.integrations.piper_x environment \
  --deployment /path/to/deployment.json --execute \
  --run-id trial-001 --instruction 'Put the two fruits in the basket.' \
  --output-dir ./environment-runs/trial-001 --host 127.0.0.1 --port 19312
```

Use the official UNI CLI in the planner environment, with the configured robot
ID and a model configured for that planner:

```bash
uni-robot-agent run --integration piper_x --robot-id YOUR_ROBOT_ID \
  --env-url http://127.0.0.1:19312 --agent codex --model YOUR_MODEL_ID \
  --action-profile direct --no-sam3 --output-dir ./runs --monitor
```

`--no-sam3` disables SAM segmentation; calibrated RGB-D remains available.
Use the usual perception options if SAM is required. There is no private
evaluation runner or `--deploy local` recipe. Each trial uses a new environment
and official CLI session. UNI owns result, trajectory and monitor artifacts.
A model completion claim is not an external judgment: `task_success` stays null.

For observation-only use, omit `--execute` from preparation/startup and pass
`--tool-profile readonly` to the official CLI. That profile composes existing
scene, skill and episode tools only. Direct and Clean sessions require an
execution-enabled environment.

### Clean mode

Start a new execution-enabled environment with `--no-depth` to publish RGB
and same-frame camera calibration:

```bash
python -m uni_robot_agent.integrations.piper_x environment \
  --deployment /path/to/deployment.json --execute --no-depth \
  --run-id trial-clean-001 --instruction 'Put the two fruits in the basket.' \
  --output-dir ./environment-runs/trial-clean-001 --host 127.0.0.1 --port 19312
```

Add `--no-camera-calibration` to that environment command for pure RGB.
Both modes use the same rectified RGB from the commissioned Body RGB-D stream.
Pure RGB omits camera intrinsics and extrinsics from all episode snapshots.
The station uses its commissioned calibration for robot control.

```bash
uni-robot-agent run --integration piper_x --robot-id YOUR_ROBOT_ID \
  --env-url http://127.0.0.1:19312 --agent codex --model YOUR_MODEL_ID \
  --tool-profile clean --output-dir ./runs --monitor
```

Clean exposes `move`, `hold`, `capture_scene` and `finish` with compact results.
SAM3 is unnecessary for this profile. See the [shared Clean contract](../../../docs/integrations.md#clean-robot-tools).

## Motion, stopping and migration

### Receive-only health diagnostics

The standard-library-only `environment/inspect.py` probe reads both coherent
pose/controller fragments and all six low-speed motor status frames. It shares
motor/controller decoding with the native transport, without importing or
constructing a write-capable SDK. Motor frames have their own receive-age bound
and do not affect pose skew/history sampling.

The Python `inspect()` call retains its existing pose-only subscription unless
`include_motor_status=True` is supplied. The CLI explicitly enables full motor
sampling. A pose-only sample never yields a healthy motor verdict.

Diagnostic schema 2 preserves `feedback_complete_and_recent` for pose fragments
and adds `motor_feedback_complete_and_recent`, `joint_driver_status`, motor
enable/fault state, `controller_status`, and `feedback_health_ok`. Missing or
expired motor data produces unknown (`null`) motor health and a diagnostic error,
not a fabricated healthy or disabled reading. Raw received frames are retained.

Exit code 0 now requires coherent pose feedback, fresh status for every enabled,
fault-free motor, and a fault-free controller in CAN joint mode. Incomplete or
unhealthy feedback returns 2; invocation/transport failures return 1. Update
consumers of schema 1 that previously used pose completeness as the exit check.
`motion_validated`, hardware identity and firmware validation remain false:
healthy receive-only feedback grants no motion authorization, proves no stop,
and clears no existing quarantine. Other processes may still control the bus.

### Native admission and stopping

Native arm feedback requires fresh low-speed status from all six motors
(`0x261` through `0x266`), in addition to the coherent pose/controller frames.
Motor status uses kernel receive timestamps and a separate 100 ms age bound
(two periods of the 20 Hz low-speed status stream). Previously it inherited
`feedback_max_age_s`: a 50 ms pose bound could reject healthy motor frames at
their normal update boundary. Existing installations now use 100 ms for motor
status without configuration edits; pose/controller age and skew retain the
configured `feedback_max_age_s` and `feedback_max_skew_s`. A newly received fault
or disabled status takes effect immediately; the age bound is not a fault debounce.
Native state exposes this bound as `diagnostics.motor_feedback_max_age_s`.
The standalone probe keeps its explicit `--max-age` bound for both streams.
These slower frames never change joint history
sampling or its timestamps. Existing bounded CAN draining and backlog checks remain.
A coherent pose can still be read for diagnostics when motor status is missing
or stale. In that case motor enable is unknown unless fresh frames already show
a disabled motor; fresh fault flags also remain effective. The diagnostic error
is retained and the aggregate reading is faulted; motion and position holding
remain blocked.
A normal aggregate arm status cannot override a motor overtemperature,
overcurrent, collision, stall, voltage or driver-error flag. Motion, measured
position holding, native speed configuration and control
resumption also require every motor's enable bit. Missing or expired
motor status fails closed. Body state retains per-motor flags, temperatures
and receive ages under `diagnostics.joint_driver_status`.

Like ARX X5, Piper-X denies motion on current per-motor evidence. A fresh fault
or disabled motor rejects admission immediately, even if another motor's frame
is unavailable. A verified no-execution preflight rejection reports the motor
health issue without starting the group-stop workflow. A later explicit request
can use fresh healthy frames without restarting Body after the earlier motor
rejection. A controller fault or invalid CAN joint mode still latches for
operator recovery.
Startup may wait for initial motor frames before constructing writers. Before
dispatch, missing or expired frames can be replaced during the bounded preflight
wait (at most 100 ms), with the same receive-age limit. Expiry rejects the
operation as `observation_stale` with no execution. Readiness uses the same
preflight check and formats the validated sample.

After dispatch, group-stop and outcome handling still apply. As on ARX X5, a
measured position hold gives the joint controller fresh measured angles. Piper-X
enables the pinned SDK's joint limit clipping with the commissioned bounds.
The stop receipt records both the raw `measured_joints_rad` and the limited
`joint_target_rad`. Holding still requires healthy motors and CAN joint mode,
and stop confirmation uses subsequent stationary feedback. Healthy feedback
alone cannot reopen the stop latch. An explicit `resume_control` requires a
matching recoverable tracking-stop receipt and fresh, stationary, healthy
feedback. The native writer never enables motors, clears faults or replays a
command on reconnect. An unrelated ROS controller sharing the hardware can still
act automatically and must remain isolated until its recovery behavior is
corrected. These guards
are CPU-validated and have not been commissioned on hardware.

Integration-local CPU regression (no CAN, SDK or model access):

```bash
python -m pytest -q uni_robot_agent/integrations/piper_x/tests/test_motor_health.py
```

`robot.json.motion_validation` selects the native preflight contract. Its
default, `collision`, preserves the commissioned swept-volume checks and
geometry requirements. Existing installations need no configuration change.
For supervised operation with the same collision-checking scope as ARX ONE,
explicitly select `command_limits` and record `operator_supervised: true` in
the calibration. This profile checks FK/IK, native joint bounds, command steps,
speeds, feedback freshness, pose tracking and measured arrival. It does **not**
check table, self or inter-arm collisions, or require camera-bracket/cable
geometry. Pinned model assets remain recorded, but collision enclosure evidence
is not a motion prerequisite in this profile. Deployment audit, Body metadata
and motion receipts identify the selected profile; they never claim collision
clearance for `command_limits`. Commissioning checks remain explicit evidence
or attributed skips, rather than being marked passed by this selection.

In `command_limits`, stationary feedback outside a native joint bound by at most
3° for J2/J3 or 0.02 rad for other joints may trigger a separate entry prefix
on the next requested operation. On each arm with an outlying joint, all joints
within 0.03 rad of a bound receive
targets 0.03 rad inside that bound, subject to the same step/speed limits.
Unaffected arms and gripper openings are retained. All transmitted destinations
remain inside native limits. The receipt reports `joint_entry_recovery` and
`requested_targets_reached: false`, requiring fresh observation and replanning.
Body sends the checked entry target once and reserves the planned travel and
settling time after dispatch. The adapter retains the previous gripper drive
command for joint-entry and IK prefixes that preserve the gripper.
Larger excursions are rejected. The entry prefix retains raw feedback and runs
only on request. A peer hold reference may be inside the same feedback envelope
and must match fresh measured joints before dispatch.
An all-arm zero return through `move_joints_group` uses strict joint bounds by
default. After station commissioning, `command_limits` installations can set
six `home_feedback_tolerances_rad` values per arm, up to 3° each expressed in
radians. The command curve starts at the nearest legal position after checking
the connection from the raw feedback. The allowance applies to feedback
throughout home, and measured arrival also requires the usual target tolerance
and settling checks. All transmitted joint targets remain inside the original
bounds. Control recovery uses the separate J2/J3 allowance and requires fresh,
stationary, healthy motor feedback.
Software stop sends a measured-position hold only when the correction to the
nearest legal target is within the joint-step limit and the applicable
feedback range. Outside that range the stop stays latched with an unconfirmed
hold. Operator and episode gripper feedback share a 1 mm margin at calibrated
endpoints.
Exact-bound feedback alone does not trigger entry. Applying the margin to all
boundary joints on the recovering arm avoids a peer joint drifting outside
while the original outlier recovers. The margin accommodates small measured
servo residuals; success still requires consecutive feedback strictly inside
the native bounds.

One `move` uses a mainline `PathCommand` and a group-only Body operation.
All arms are preflighted, including measured holds for idle arms. The public
command limit is 24 path segments. `grasp`, `release` and `hold` preserve their
control-period duration through `min_duration_s`. Bounded prefixes report
confirmed progress; unknown execution is never replayed. The shared replanning
executor owns observation barriers after failed actions.

### Registered-site planning and diagnostics

Cartesian requests interpolate the registered grasp-site position linearly and
orientation along the shortest SO(3) arc. Body converts every sampled site pose
to its flange pose using `control_offset_m`. Calls that omit the offset retain
a zero-offset flange reference. Work and duration bounds include rotational
control-offset travel and acceleration.

Installations retain the default `motion_validation=collision` profile. The
commissioned `command_limits` profile is also supported with explicit operator
supervision, native range/step checks and a separate near-bound entry receipt.
Its descriptions and audits expose `collision_checking_enabled=false`.

The planner caches the calibrated serial chain and uses an analytic geometric
Jacobian with SciPy's bounded trust-region solver. Native joint bounds apply
throughout the search. The seed fast path uses 1 mm / 0.02 rad tolerances and
optimized candidates use 2 mm / 0.02 rad. Path sampling refines joint changes
above 0.15 rad, with at most five refinement levels and 512 sampled intervals
inside the existing cancellation/time budget. Collision mode applies configured
swept-volume checks to each admitted connection. Command-limit mode applies
native range and step bounds.
A failed local solve returns the failed path fraction, position/rotation
residuals, candidate joints and active bounds. Endpoint-only checks try the last
verified and measured-start seeds and report their limited search basis.

Execution uses componentwise monotone cubic joint interpolation through the
checked waypoints. Cartesian moves at the flange or commissioned grasp site
use the same continuously bounded FK clock as all-arm zero returns through
`move_joints_group`.
The clock varies progress along the curve within the commissioned joint speed,
joint step, Cartesian speed, acceleration, rotation and step limits. Cartesian
limits cover both the flange and TCP. The clock uses a uniform phase grid to
fit smooth speed ramps, then certifies the selected ramp across every IK knot. Body records the bounds in
`trajectory_timing`. Hold-only paths and requests with another
control offset use the original serial-chain timing. The swept joint boxes
are preflighted again with the configured tracking uncertainty.
An arm calibration can specify `joint_speed_limits_rad_s` with six positive
values in CAN joint order. Each must be within the arm's commissioned joint
speed limit. Both trajectory clocks apply the individual limits. The FK
receipt includes the configured limits and certified speed bounds for each
joint. Installations that omit the field use the arm-wide joint speed limit.
Near-bound entry retains its single verified legal endpoint command.
Each published sample validates the connection from fresh measured joints and
keeps tracking, stopping and final-arrival verification.
Command ticks use a fixed time base, including feedback and transport work in
each period. Feedback checks continue between command submissions.
The optional robot setting `trajectory_frequency_hz` sets the target rate
for these certified Cartesian moves and built-in home. It ranges from
`control_frequency_hz` through 30 Hz and defaults to the control rate.
For example, a site can select 20 Hz trajectory targets while retaining 10 Hz
tool steps and hold durations. The receipt reports `command_frequency_hz`.
Check actual send intervals and tracking under load when commissioning a rate.
A lagging arm can complete a checked interval through smaller commands. A
connection that exceeds its bounds ends the acknowledged prefix at the last
sent target, with `prefix_reason=measured_start_step` and `prefix_details`
containing the measured/target deltas and limits. Unknown sends retain their
uncertain outcome and receipt identity.

Tracking deviations and arrival timeouts retain `tracking_error`, the original
reason and a `partial` outcome when all command sends and all measured-joint
hold sends return successfully. The environment then verifies terminal receipts,
fresh stationary feedback and readiness before admitting recovery through the
shared replanning flow. Failed sends, lost feedback and failed holds retain
unknown outcomes and operator recovery.

Each evidenced tracking hold has a unique `stop_id`. After the environment
confirms terminal receipts and fresh stationary feedback, it acquires a new
lease and invokes the Body's `resume_control` procedure for every arm with that
identifier. The native adapter validates post-hold feedback, controller mode,
faults and joint bounds, then reopens both Body and SDK writer admission.
Recovery changes admission state only. The environment rechecks readiness
before accepting a new motion. Unknown sends, failed holds and explicit estops
retain blocked admission. Upgrade environment and Body together to enable this
procedure. Existing drivers expose their supported native procedures explicitly.

Time-limited paths retain caller and gripper duration requirements while each
shortened curve recomputes its own geometric duration bounds. A reachable
prefix can therefore fit the action budget even when the complete path exceeds
it. Every selected curve receives the same swept-volume preflight and final
arrival confirmation.

### Native settling and joint holds

`robot.json.tracking_limits` configures native feedback tracking and settling.
Omitted fields use the defaults below. Existing installations can load their
current files and receive these defaults. The Body publishes the effective
values in each arm's `tracking_limits` metadata.

| Field | Default | Meaning |
|---|---|---|
| `settle_position_m` | 0.030 | Measured grasp-site position error |
| `settle_rotation_rad` | 0.20 | Measured grasp-site rotation error |
| `settle_joint_rad` | 0.10 | Held-joint error and hold-report threshold |
| `settle_gripper_opening` | 0.05 | Normalized error for a fully open gripper |
| `settle_duration_s` | 0.05 | Continuous in-tolerance confirmation interval |
| `settle_max_gap_s` | 0.04 | Maximum gap between confirmation samples |
| `settle_timeout_s` | 0.60 | Maximum final-arrival wait |

Settle position and rotation tolerances must fit within the corresponding
tracking limits. Confirmation requires at least three distinct fresh samples
after the final command, with the arm stationary. Execution reserves the settle
timeout and stop allowance before dispatch. Tool-side `standard`, `approach`
and `precision` profiles continue to judge the final measured target error.
Native settling now uses its independent configuration in both validation
profiles. Collision-mode installations that used the strictest motion profile
for native completion should explicitly set their desired settle tolerances.

A fully open target waits for measured calibrated opening within tolerance
through the same confirmation interval. Closing and intermediate targets retain
tool-side opening feedback. A truncated path that has only submitted an
intermediate opening reports `gripper_opening_deferred=true` and completes its
verified prefix with that submitted command.

`hold_reports` records each held arm's peak and final joint error, cumulative
joint/position/rotation drift, arrival verification and feedback timing. A
reference begins with the first measured hold and persists across hold calls.
A verified active Cartesian arrival establishes a new reference. Rejected
preflights preserve the previous reference. References live for the Body's
lifetime. Drift exceeding a settle threshold produces `deviation_warning` in
the report. Native tracking, collision, freshness and stopping checks continue
throughout the operation. Interrupted operations retain their hold evidence in
receipts and shared gripper feedback.

SocketCAN feedback uses kernel RX timestamps converted to the host monotonic
clock. The background receiver and the caller drain the same nonblocking socket
under one lock. A read can consume a fresh burst itself. It must observe the
queue empty and pass the existing age and skew checks before using the data.
Buffered frames retain their kernel receive times. Persistent backlog and
invalid timestamps still fail freshness checks. Diagnostics retain receive delay and
socket-drop counts. Observation timestamps use the oldest contributing fragment
and publish `source_semantics=host_can_kernel_receive`. Upgrade the environment
and Body together for this timing contract. Existing recorded
`host_can_receive` and `controller_status_publication` histories remain readable.

Environment diagnostics expose `planning_errors`, `prefix_reason` and
`prefix_details` in the shared tools' `feedback.stop_evidence`. These additive
fields require matching planner, environment and native runtime versions for
end-to-end visibility. Historical evaluation records keep their original source
revision and behavior. Validate a new deployment with offline replay and a
separately identified operator-supervised hardware trial.

A fresh moving sample after native prefix arrival can leave `stop_confirmed`
unset and the shared replanning gate in `operator_required`. Later observations
can show stillness while the gate continues to require operator recovery. This
prefix-recovery limitation remains open.

If an assembled camera set ages past the configured freshness limit, the
adapter discards it and makes up to two new acquisitions. Each attempt uses a
new request timestamp and the original freshness and alignment checks. Other
camera errors propagate immediately. Observation provenance records the number
of attempts as `capture_attempts`.

Stop the environment with Ctrl-C or SIGTERM. Like ARX, its exit handler calls
`backend.finish("operator_cancelled")` on a separate thread outside the action
lock. Body closes admission and verifies fresh stationary feedback. Piper uses
measured joint-position holding for software stopping; this is not a certified
hardware emergency stop. Keep the station's physical stop available during use.
Stop evidence reports three distinct fresh stationary samples separately from
hold-request errors and quarantined operations. Stationary feedback does not
prove target arrival, clear quarantine, replay a command, or certify a failed
hold. These failures remain blocked for operator recovery. Upgrade and restart
the native arm Body and environment together to use the updated entry behavior.
On restart, quarantine is reconstructed from every unknown operation in the
journal, regardless of list pagination. Only persisted acknowledgements for the
specific device and operation can clear its quarantine; the receipt stays unknown.

Migration from experimental v2 requires matching packages and restarted native
services. Regenerate host configuration for `integrations.piper_x.body`. Old
`services.body`/`integrations.body_gripper` imports, `coordinated_path_v1`, the
64-segment budget, `continuous.py`, private `eval` runner and
`stop --request-id --query` command are not retained. Scalar environments do not
advertise device `/interrupts`; use the lifecycle stop above. Readonly
finalization does not acquire control or transmit a stop.

## Validation boundary

CPU tests use synthetic deployments, Body devices and local HTTP. They cover
identity/resource isolation, readonly operation, group commands, receipt
reconciliation without replay, partial/unknown outcomes, camera loss and
lifecycle stopping. They cannot establish physical clearance, calibration
accuracy, CAN timing or task success.

From a source checkout with the `piper_x` extra and pytest installed:

```bash
PYTHONPATH=.:tests python -m pytest tests/test_piper_x*.py
PYTHONPATH=. python scripts/validation/tool_composition.py
```

Two supervised dual-arm trials on 2026-11-13 used the official Codex CLI,
640x480 RGB-D at 15 Hz, the `command_limits` profile, calibrated per-arm
kinematics and the 0.03 rad entry margin documented above. Both trials placed
the apple with the left arm and the orange with the right arm into one basket.
One trial was accepted with confirmed idle stopping. The other was rejected
as `execution_uncertain`: its final right-arm withdrawal exceeded the existing
30 mm tracking threshold (30.66 mm), retaining the unknown receipt and
quarantine. Later stationary feedback did not change that outcome. The cause
of this tracking deviation remains unresolved; the successful trial is not
evidence that it has been fixed.

These are limited station observations, not a reliability benchmark or
validation of the collision profile. Neither trial had an automatic physical
task evaluator (`task_success` remained null); fruit placement was reviewed
from the final episode images. Keep station files, credentials, measured
calibration and run artifacts outside source. A new installation still needs
its own commissioning and validation.
The journal-recovery and authorization fixes added during PR review have CPU
regression coverage only; they were not deployed for those trials.
See [source attribution](SOURCE.md).
