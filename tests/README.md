# Tests

Run `uv run --locked --project tests --with ./src/catbot_sim python -m pytest -m 'not ros' tests`
for pure scenario helpers, randomized settings validation, mapping contract and
real subprocess supervision checks. The `tests/` uv project (Python 3.14,
pinned in `tests/uv.lock`) moved here with `catbot_policy`. CI also runs the policy
suite (`src/catbot_policy/test`) with its per-file coverage floors
(`runtime.py` 92%, `deployment.py` 90%), and the ROS policy-smoke and
supervisor-gate tests in the ROS job.

The ROS job uses normal colcon discovery to build the workspace, including the
shared packages linked from `src/` into the pinned catbot-common source and
the local `src/catbot_policy` / `src/catbot_supervisor_orin`. It checks that colcon discovers exactly one copy
of each shared package at its `src/` path, then runs the ROS scenario,
diagnostics, camera-calibration, ground-tracker, policy-smoke, and
supervisor-gate tests with pytest
plugin autoload disabled. It launches the real `simulation_orin.launch.py` entry
point with camera/Foxglove disabled and the shared stdlib fake worker replacing
both external workers. It requires both adapter nodes, `/policy/contract`, and
actuator commands matching the shared fixture, without a Pi protocol peer. It verifies standby visualization in `robot/world`,
explicit run, pause/hold, policy stop, crash fault, recovery, and re-enable through
the same service endpoints as the hardware dashboard. No hardware or model artifacts are required. Missing ROS
bindings fail this job instead of skipping it.

Unit launch tests use `fixtures/launch_defaults.yaml` and explicit CLI overrides,
then check typed node parameters and placement (policy always on the Orin;
only the Pi supervisor starts remotely, for `physical_orin`). Mapping and SSH tests
also supply controlled inputs; deployment tuning in `scenarios.yaml` and robot
calibration should not change their expectations. Assert resulting behavior
rather than reproducing parameter tables or counting internal resources.

The single golden file lives in Catbot; CI checks it out test-only at
`external/Catbot/tests/fixtures/contract.json` (never a submodule).
Do not copy it here. CI requires 51% coverage for scenarios.py and 95% separately
for worker_process.py, mapping.py, config.py, remote.py, remote_supervisor.py, and
bridge.py. Each module is explicitly included in collection, so an unimported
module cannot disappear from the report. `tests/check_coverage.py` reads these
floors from the workflow arguments; it does not hard-code module names.

Bridge unit tests double the ROS boundaries and exercise initialization, command
validation, feedback, watchdogs, metrics and worker loops. The separate ROS job
checks actual message types and launch behavior. Supervisor tests cover lease
expiry/renewal, disconnect, shutdown signals, escalation and descendant cleanup
after the launch leader exits. Real local process tests verify workers are reaped
after lease expiry, disconnect, signal shutdown and SIGKILL escalation, including
a stubborn descendant surviving its launch leader. SSH and target hardware are
not required.

The Orin-hosted scenario checks require the `catbot_supervisor` core package
from the pinned catbot-common dependency. The physical Orin ROS scenario test uses synthetic
sensor input and a Pi protocol peer to exercise
probe/clock replies, preflight, explicit policy start, forwarding acknowledgements,
verified readiness, telemetry tags and the status service. It does not launch Pi
hardware or introduce a separate joint-repository test framework. The physical
Orin launch starts disarmed Pi infrastructure over SSH by default.

Shared-profile tests use explicit joint/transmission fixtures, vary offsets and
sensor lever arms, check forward/inverse measured feedback, and reject mismatched
Pi/Orin/rollout hashes. The ROS scenario runs both legacy mapping and resolved
profile inputs. Deployment calibration values are not test expectations.

The collection hook returns no decision for ordinary directories so pytest can
exclude virtual environments, including disposable mutation environments.

Orin launch starts the Pi services over SSH by default, with `start_pi:=false`
preserving separate Pi management. The ROS test covers both paths, replacing SSH
with a lease-reading stand-in so no hardware connection is made. Remote command
tests execute the shared-environment/ROS-overlay chain with a harmless ros2 probe;
the existing process-group tests cover lease expiry and descendant cleanup.

The ROS mount test uses a vertical, downward-tilted camera, an independent factory
IMU rotation, and a nonzero lever arm. It checks body pose/velocity, refuses
missing IMU TF, and resolves the native cloud frame against the model body frame
through their common gravity-aligned map root. It covers camera-aligned and
gravity-aligned odometry origins, requires map-to-odom TF, and preserves real
body tilt while correcting the reference axes. Mount inputs are explicit test values;
deployment offsets can be tuned without changing the test.

`test_camera_calibration.py` checks recovery of known camera tilt/height, retained
unobservable components, spherical-foot geometry, noisy-floor/outlier rejection,
depth decoding and atomic calibration files. `test_ros_camera_calibration.py`
exercises the real ROS start/preview/save/cancel flow with synthetic depth, TF,
encoder and supervisor publishers, including policy/fault/motion interlocks.
It is required in the ROS CI job and does not contact physical hardware.

`test_ground_geometry.py` uses real Open3D plane detection against synthetic floor,
wall and person point clouds, including a visible minority floor and complete
obstruction. `test_ground.py` checks startup consensus, large and accumulated drift,
continuous slow drift during verification, repeated corrections, duplicate frames, gaps,
manual reset, and obstruction warning/error/recovery transitions.
`test_ground_worker.py` exercises the real isolated estimator, recovery after a
child exit, reuse after an invalid scene, and process cleanup.
`test_physical_ground.py` doubles ROS boundaries to check retained feedback
correction during reset, ignored pre-reset work, asynchronous fitting and stale
depth. These are software checks, not learned standing or ZED hardware evidence.

The ROS scenario regression uses capture-time TF with immediate and delayed
depth. It checks first acquisition while the Policy worker is active, synchronized
TF/body-height corrections, live reset through the real service, uninterrupted
otherwise-valid feedback during reset/obstruction, automatic recovery, and
unchanged joint timestamp rejection. Catbot's supervisor ROS regression checks
that Ground tracker errors appear in status while the Pi gate can remain running.
`test_ros_ground_tracker.py` observes real ROS topics and the reset service for
Operator cmd override/release, uninterrupted feedback, ignored pre-reset depth,
and one warning/error log pair per obstruction episode.

Run the optional mutation campaigns using the separate locked environment and
disposable snapshots described in [mutation/README.md](mutation/README.md).

The dedicated estimator samples at most 4000 nearby points and runs outside the
ROS interpreter. Depth can be up to `ground_depth_timeout` (0.75 s) old at
submission and completion; CameraInfo must match projection/frame/dimensions but
need not have the same timestamp. Control sensor freshness remains unchanged.
The filter verifies five distinct frames over two seconds, extends repeated
correction verification to four seconds, and inhibits Operator cmd rather than
stopping the Policy worker. First acquisition blocks feedback; subsequent reset
retains the existing correction and publishes explicit verification status.

The physical model preview also tolerates an out-of-sync Pi joint clock when
joint messages arrive freshly, are valid, and IMU/odometry timestamps agree.
It uses receipt age for those joints and labels the snapshot preview-only;
policy feedback remains blocked until the original timestamp checks pass.


For the all-local CPU path with real workers, run
`pytest -m ros tests/test_ros_simulation_runtime.py` in the prepared ROS Humble
environment. Set `CATBOT_SIM_RUN` to a disposable synthetic run containing
`config.json`, `model.xml`, and `training-bundle`, and `CATBOT_SIM_ENVIRONMENT`
to its prepared Python 3.14 worker environment. This separate integration check
starts the actual `simulation_orin` launch without a Pi peer or fake workers. It
requires policy commands, advancing feedback timestamps, positive policy and
physics rates, and the configured-model provider contract. A synthetic untrained
actor establishes the software path, not a learned standing or walking behavior.

Simulation supervisor unit tests cover session/replay rejection, verified readiness,
complete bounded targets, action freshness, standby, pause, stop, process exit,
startup timeout, emergency and explicit recovery. The first physics step retains
its startup budget for kernel compilation before the normal action watchdog applies.

Process launches use a validated argv sequence: command strings, shell mode,
NUL bytes and executable overrides are rejected. Executables resolve against
the child environment before spawning. Remote Pi startup sends structured
environment/overlay paths and argv to a fixed Bash bootstrap; source files
remain trusted executable configuration. The shipped supervisor retains its
stdin lease and process-group cleanup. Offline jobs remain configuration
allowlisted by Jobs; the resource wrapper resolves its executable before
applying limits and replaces itself with execve, retaining PID and signals.
The three narrow S603/S606 exceptions remain at these execution boundaries.
