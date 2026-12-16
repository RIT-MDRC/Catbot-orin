# Orin Supervisor deployment

`physical_orin.launch.py` starts the Catbot `catbot_supervisor_orin/orin` service host
alongside the sensing/kinematics bridge. By default it also starts the Pi's
Foundation/RPi Supervisor launch over SSH. It does not start policy inference or
enable motion. Use `start_pi:=false` when the Pi services are managed separately.
Policy always runs on the Orin; the Pi-hosted policy scenarios
(`physical_pi`, `simulation_pi`) were removed 2026-12-11.

Orin-owned settings live in `src/catbot_launcher/config/orin_supervisor.yaml`.
Existing scenario arguments select policy artifacts, device and worker paths.
The supervisor receives the scenario name and all policy settings; policy process
start is an explicit operator action after Orin preflight succeeds. Hardware
policy validates the bridge's `/policy/contract` before reporting ready.

```bash
# On Orin, after building and sourcing the pinned packages:
ros2 launch catbot_launcher physical_orin.launch.py
# Orin-only orchestration when the Pi services are already running separately:
ros2 launch catbot_launcher physical_orin.launch.py start_pi:=false
# With start_pi:=false, start the Pi separately after sourcing its ROS overlay:
ros2 launch catbot_supervisor_pi rpi.launch.py
```

The physical launch forwards the resolved Orin-owned robot profile to the Pi.
Legacy `mapping_file` launches must also provide the Pi's `remote_mapping_file`.
The SSH path uses `remote_host`, `remote_user`, `remote_environment`,
`remote_ros_overlay`, `remote_mapping_file`, and `remote_network_interface` from
`scenarios.yaml`. Prepare/build the Pi first and configure passwordless SSH from
Orin. The default overlay is `/home/catbot/.local/share/catbot/ros/install/setup.bash`,
created by `catbot setup` on the Pi. The shared environment file supplies ROS and
DDS settings before the overlay is sourced. Stop separate Pi/Orin launches before
using the combined launch. Stopping it closes the SSH lease; the remote supervisor
shuts down its Pi process group, with escalation if it does not exit.

These launches start infrastructure only: camera/sensors, kinematics/visualization
bridge, diagnostics, Foxglove Bridge and the Orin service host. Pi boot only
disarms. No policy, calibration, homing or registered control script starts
automatically. With fresh Pi probes and passing preflight, stopped policy is a
healthy `standby` heartbeat, not a degraded condition. Actual resource, clock,
worker and action-stream failures remain reported; a crash is not standby.
Pi status is `idle` (disarmed) until a script is explicitly requested. Service
readiness does not mean that the robot has already been armed or calibrated.

Install the `ritmdrc.catbot-extension-<version>.foxe` asset from the latest
[Catbot controls release](https://github.com/RIT-MDRC/Catbot-orin/releases)
in Foxglove, import
`foxglove/main-dashboard.json` into Foxglove (Layouts > Import from file), and
note that `foxglove/software-estop.json` is the standalone e-stop layout.
This is exported-layout JSON, not the SDK notebook format. Connect to `ws://<ORIN-IP>:8765` using the shared ROS domain and
discovery settings. Then choose operations in Foxglove:

- **Home robot** requests `home_robot` on the Pi. All knees and flexion/extension
  actuators home in one eight-axis batch; all must finish before arming. It requires
  operator clearance before abduction homing and leaves homed axes armed/holding.
- **Motor calibration** requests full calibration for all 12 actuators in
  parallel, then homes all knees and flexion/extension together
  (`flk, frk, blk, brk, flf, frf, blf, brf`). It waits for all eight to finish
  before arming them, then homes and arms back abduction. It
  moves `flf, frf` to +30 degrees, waits for them to settle, then homes
  and arms `fla, fra`, then returns `flf, frf` together to 0 degrees and waits
  for settled measured feedback. Each homing group must fully return to IDLE before arming;
  the sequence ends in local holding with policy forwarding disabled. See the
  pinned Catbot supervisor README for the completion checks and timeouts.
  Script arming requests closed loop (state 8) only and confirms readiness; it
  does not write trajectory limits, controller modes, or a hold-position target.
  Explicit position moves select position/trapezoidal mode and enter closed loop
  automatically, preserving speed/acceleration limits. Policy forwarding still
  requires the separate RUN request. Emergency latches Foundation move/arm
  commands until the Pi's explicit recovery confirms stopped axes and clears the latch.
- **Start policy (no motor commands)** requests only the Orin `policy` job.
  It does not run any robot script, clear faults, home or arm motors.
- **RUN — ENABLE POLICY MOTION** is a separate explicit request after the motors
  are ready and policy readiness/fresh actions are verified.
- **Pause** holds the last targets. **Stop policy — keep holding** closes Pi
  forwarding before stopping inference; **E-STOP** disarms and stops policy.
- **Run named script** accepts any installed registry name shown in
  `available_scripts` on `/rpi/supervisor/status`, including future entry points.

Actuator faults/readiness failures latch emergency with `stop_behavior: hold_healthy`:
policy forwarding stops, healthy closed-loop axes hold their measured positions,
and faulted/unavailable or homing/calibrating axes receive IDLE. No speed or
acceleration limits change and no axis is re-armed. Clear the underlying fault,
then explicitly call `/rpi/supervisor/recover`; it leaves existing holds intact
and does not resume a script or policy. After this recovery, `idle` describes the
supervisor gate, and some motors can still be in closed loop.

Explicit **E-STOP**, link/action watchdogs, stale Foundation feedback, unhealthy
Pi readings and script timeouts still disarm all axes (`stop_behavior: idle_all`).
E-stop overrides a holding fault and requires confirmed IDLE before recovery.

Starting inference and executing a robot control script are independent. Local
scripts need Pi/body health, not an active policy; scripts needing the Orin link
must include an explicit `wait_link` step. Starting policy may fail until
preflight/providers are healthy, and never implicitly enables robot motion.
The CPU kinematics worker is infrastructure and runs at launch even in hardware
mode; it needs the saved run's model/config to match its installed training
revision. A config-schema mismatch in that worker must be repaired with the
existing `catbot_policy.rollout_setup.prepare_rollout` helper before the full
stack can become healthy. It is not evidence that a trained policy was started.

`simulation_orin.launch.py` starts the simulator and a local simulation supervisor
in standby, without a Pi connection. It exposes the existing dashboard's
`/orin/supervisor/job` and `/rpi/supervisor/{run,idle,policy_stop,emergency,recover}`
services. Run prepares/restarts the Policy worker and enables forwarding after
verified, fresh actions arrive. Idle holds the last joint targets with physics
running; policy_stop also stops inference. A crash, stale action stream, or
emergency latches a fault: recover stops the worker and returns to standby, then
an explicit run is required. Standby body visualization and joint feedback remain
available. MC readiness is unavailable; no hardware health is synthesized.
The local supervisor publishes `/rpi/supervisor/status`,
`/orin/supervisor/heartbeat`, and both supervisors' `get_status` services; it does
not emulate physical preflight, Pi leases, resource telemetry, or hardware scripts.
Its heartbeat therefore always reports `preflight_passed=false` with the reason
that hardware preflight is unavailable; standby is conveyed by the status mode.
Malformed job requests (unknown job or operation) are refused without latching
a fault; only operational failures latch one.
Physical and simulation sessions must use separate ROS domains if run together.

The shared Catbot package documents the API. Useful endpoints:

- `/orin/supervisor/heartbeat` (20 Hz): link facts, process existence, verified
  readiness, bundle hash, load error and preflight verdict.
- `/orin/supervisor/telemetry` (1 Hz): CPU/GPU, thermal, memory/disk and run tags.
- `/orin/supervisor/job`: legacy start bool plus explicit start/stop/restart.
- `/orin/supervisor/get_status`: version 1 JSON, optionally one job.
- `/rpi/supervisor/script` with `restart_policy`: safe explicit robot-side restart;
  the Pi returns to ready, awaiting an explicit run request.

There is no automatic restart. Freshness failures block forwarding immediately;
the Pi latches emergency after the configured persistence window (default 1 second).
Hard faults still latch immediately. Healthy heartbeats alone cannot clear a
missing action stream. First-ever streams are reported as waiting during bounded
boot grace, with motion blocked. Actor warmup completes before worker readiness.
Sequence gaps are judged on the Pi. A restart requested directly while the Pi is
ready/running will trip its safety gate; use the Pi restart script instead.

Readiness is not process existence. Orin must pass timestamp-based skew bounds,
resource limits and a device probe before a policy starts. Actual actor checksum
verification/load and the bridge contract then determine readiness. Missing or
stale facts fail closed. ROS clocks must be synchronized; clock probing measures
an offset bound and does not configure NTP/chrony.

See the pinned Catbot supervisor README for recording and allowlisted offline
jobs. Live shadow simulation remains gated on target timing validation.

## Verification boundary

Each repository tests its own code and shared ROS contracts. Catbot exercises its
real Pi/Orin nodes with hardware/resource doubles; Orin tests its real scenario
launch with a Pi protocol peer and fake inference/kinematics workers. No separate
joint-repository test framework is introduced.

Before marking target verification complete, use an isolated ROS domain with no
physical Foundation subscribed and check on the real Orin: heartbeat/telemetry,
preflight including skew, Pi-script-driven start/stop/restart, verified bundle ID,
stale action degradation, probe-lease expiry, and process cleanup. A simulated
peer does not establish physical CAN safety, camera health, or CUDA compatibility.

When the Pi is powered off, launch Orin with `start_pi:=false`. Orin status now
includes `pi.available`, `pi.state` (`waiting`, `connected`, `lost`), and the age
of its last supervisor probe. Missing probes produce an actionable `Pi unavailable`
reason before clock preflight errors. This does not claim to detect electrical
power: a disconnected network or stopped Pi supervisor has the same observation.
Policy and motion remain blocked until fresh Pi communication is restored.

Hardware kinematics now uses the pinned rollout worker's native MuJoCo projector.
It does not initialize the training/mjlab/Warp runtime; simulation retains that
backend. Use `device:=cpu` for the hardware projector. The contract and measured
feedback layout are unchanged, with real producer/backend parity tests in the
rollout repository. Policy readiness still requires actual measured feedback and
all Pi gates; faster contract delivery does not bypass those requirements.

## Ground tracker status and live reset

Orin publishes typed `catbot_interfaces/GroundTrackerStatus` on
`/orin/supervisor/ground/status` and
includes the same `ground` object in `/orin/supervisor/get_status`. Its state is
`active` (tracking), `starting` (first acquisition), `resetting` (manual or automatic
verification), or `error` (floor unavailable beyond the grace period). It reports
`confidence_percent`, `correction_cm` (last applied signed change), `error`,
`detail`, `operator_cmd_overridden`, `using_previous_correction` and source age.
Confidence is a floor support/residual and verification score, not a calibrated
probability. Missing/stale source status is explicitly reported instead of
retaining old confidence as current.

Ground tracker errors are reported independently of the heartbeat's link/fault
verdict. They override Operator cmd to zero without automatically stopping the
Policy worker or disarming MC. The configured world frame must remain gravity
aligned. Fresh Policy feedback continues with the retained correction during
verification; existing unrelated safety protections remain active.

Use `/camera/ground/reset` (`std_srvs/srv/Trigger`, empty request) for manual
reacquisition. The response acknowledges the request; completion appears in
status. No Foxglove layout is changed. See [Ground tracker behavior](SIMULATION.md)
for thresholds, obstruction logs, automatic recovery, and the effective command
path. Install the pinned `catbot_sim` Python dependencies in the ROS interpreter
before rebuilding the workspace.
