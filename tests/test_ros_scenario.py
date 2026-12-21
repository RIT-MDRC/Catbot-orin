"""Launch the real scenario, both ROS adapters, and stdlib fake workers."""

import contextlib
import copy
import importlib
import json
import math
import os
import signal
import subprocess
import threading
import time
from pathlib import Path

import pytest
import rclpy
from catbot_supervisor_orin.process import (
    resolve_executable,
    run_process,
    start_process,
)
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import Imu
from std_msgs.msg import String, UInt64
from std_srvs.srv import Trigger
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from catbot_interfaces.msg import (
    ActuatorKinematicState,
    ActuatorPositionCommand,
    BodyKinematicState,
    ClockProbe,
    ClockReply,
    OrinHeartbeat,
    OrinTelemetry,
    PolicyAction,
    PolicyActionAck,
    PolicyMetrics,
    PolicyReady,
    SupervisorStatus,
)
from catbot_interfaces.srv import GetSupervisorStatus, SupervisorJob

pytestmark = pytest.mark.ros
PROJECT_ROOT_DIR = Path(__file__).resolve().parents[1]
FIXTURES = PROJECT_ROOT_DIR / "external/Catbot/tests/fixtures"


def test_colcon_discovers_one_copy_of_each_shared_package(tmp_path):
    output = run_process(
        [
            resolve_executable("colcon"),
            "--log-base",
            str(tmp_path / "colcon-log"),
            "list",
        ],
        cwd=PROJECT_ROOT_DIR,
        text=True,
        capture_output=True,
        check=True,
    ).stdout
    packages = {}
    for line in output.splitlines():
        name, path, _ = line.split("\t")
        packages.setdefault(name, []).append(path)
    for name in (
        "catbot_description",
        "catbot_interfaces",
        "catbot_policy",
        "catbot_supervisor",
        "catbot_supervisor_orin",
    ):
        assert len(packages.get(name, [])) == 1, output
        source = PROJECT_ROOT_DIR / packages[name][0]
        assert source.absolute() == PROJECT_ROOT_DIR / "src" / name
        # catbot_policy and catbot_supervisor_orin are owned by this
        # repository; the rest are symlinks into catbot-common.
        expected = (
            PROJECT_ROOT_DIR / "src" / name
            if name in ("catbot_policy", "catbot_supervisor_orin")
            else PROJECT_ROOT_DIR / "external/catbot-common/src" / name
        )
        assert source.resolve() == expected


@pytest.mark.parametrize("camera_aligned_odom", [False, True])
@pytest.mark.parametrize("measured_camera_height", [False, True])
def test_vertical_camera_mount_aligns_body_cloud_and_factory_imu(
    camera_aligned_odom, measured_camera_height
):
    physical_inputs = importlib.import_module("catbot_sim.physical").PhysicalInputs
    inverse = importlib.import_module("catbot_sim.physical").inverse
    multiply = importlib.import_module("catbot_sim.physical").multiply
    scene_publisher = importlib.import_module("catbot_sim.visualization").ScenePublisher

    # Right lens on top, pitched down 30 degrees; explicit inputs, independent
    # of deployment tuning. Native cloud and factory IMU frames stay camera-owned.
    mount = [
        0.6830127018922194,
        -0.6830127018922193,
        0.1830127018922193,
        0.1830127018922193,
    ]
    c, s = math.cos(math.pi / 6), math.sin(math.pi / 6)
    mapping = json.loads((FIXTURES / "contract.json").read_text())["mapping"]
    rclpy.init()
    node = rclpy.create_node(
        "camera_mount_test",
        parameter_overrides=[
            Parameter("body_from_camera_wxyz", value=mount),
            Parameter("body_to_camera_xyz", value=[0.3, 0.0, -0.03]),
            Parameter("imu_mount_from_tf", value=True),
            Parameter("world_frame", value="mount/map"),
            Parameter("ground_height_offset", value=0.35),
            Parameter(
                "camera_ground_height", value=0.43 if measured_camera_height else 0.0
            ),
            Parameter("camera_height_frame", value="mount/cloud"),
            Parameter("imu_includes_gravity", value=False),
        ],
    )
    node.lock = threading.Lock()
    try:
        inputs = physical_inputs(node, mapping)
        native_tf = StaticTransformBroadcaster(node)

        def transform(parent, child, position, quaternion):
            message = TransformStamped()
            message.header.stamp = node.get_clock().now().to_msg()
            message.header.frame_id, message.child_frame_id = parent, child
            (
                message.transform.translation.x,
                message.transform.translation.y,
                message.transform.translation.z,
            ) = position
            (
                message.transform.rotation.w,
                message.transform.rotation.x,
                message.transform.rotation.y,
                message.transform.rotation.z,
            ) = quaternion
            return message

        # ZED's local odom starts at the tilted camera: identity odom->camera
        # while map->odom supplies the gravity alignment. Also exercise an
        # already gravity-aligned odom source.
        odom_rotation = mount if camera_aligned_odom else [1.0, 0.0, 0.0, 0.0]
        camera_rotation = [1.0, 0.0, 0.0, 0.0] if camera_aligned_odom else mount
        camera_position = (
            [0.9 * c + 0.13 * s, -0.9 * s + 0.13 * c, 2.2]
            if camera_aligned_odom
            else [0.9, 2.2, -0.13]
        )
        world_odom = transform(
            "mount/map", "mount/odom", [0.4, -0.2, 0.1], odom_rotation
        )
        camera = transform(
            "mount/odom", "mount/camera", camera_position, camera_rotation
        )
        cloud = transform(
            "mount/camera", "mount/cloud", [0.0, 0.04, 0.0], [1.0, 0.0, 0.0, 0.0]
        )
        native_tf.sendTransform([camera, cloud])

        def until(predicate):
            deadline = time.monotonic() + 5.0
            while not predicate() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.01)
            assert predicate()

        def sample(orientation=None):
            stamp = node.get_clock().now().to_msg()
            imu, odom = Imu(), Odometry()
            imu.header.stamp = odom.header.stamp = stamp
            imu.header.frame_id = "mount/imu"
            # Factory IMU is rotated 90 degrees around camera Z. These sensor
            # values describe body angular velocity [0,0,1], not camera rates.
            imu.angular_velocity.x, imu.angular_velocity.y = -c, s
            odom.header.frame_id, odom.child_frame_id = "mount/odom", "mount/camera"
            (
                odom.pose.pose.position.x,
                odom.pose.pose.position.y,
                odom.pose.pose.position.z,
            ) = camera_position
            (
                odom.pose.pose.orientation.w,
                odom.pose.pose.orientation.x,
                odom.pose.pose.orientation.y,
                odom.pose.pose.orientation.z,
            ) = camera_rotation if orientation is None else orientation
            (
                odom.twist.twist.linear.x,
                odom.twist.twist.linear.y,
                odom.twist.twist.linear.z,
            ) = [0.2 * c, -0.2 * s, 0.6]
            joints = BodyKinematicState(
                stamp=stamp,
                actuators=[
                    ActuatorKinematicState(actuator_name=name, valid=True)
                    for name in mapping["actuator_names"]
                ],
            )
            for name, message in (("imu", imu), ("odom", odom), ("joints", joints)):
                inputs.receive(name, message)
            return inputs.snapshot([0.0, 0.0, 0.0])

        until(
            lambda: inputs.tf_buffer.can_transform(
                "mount/camera", "mount/cloud", Time()
            )
        )
        assert (
            sample() is None
        )  # Missing gravity alignment must not silently use identity.
        native_tf.sendTransform([camera, cloud, world_odom])
        until(lambda: inputs.tf_buffer.can_transform("mount/map", "mount/odom", Time()))
        if measured_camera_height:
            inputs.camera_height_frame = "mount/missing_center"
            assert sample() is None
            assert inputs.odom_frame is None
            inputs.camera_height_frame = "mount/cloud"
        assert sample() is None  # Factory IMU calibration is still required.
        h = math.sqrt(0.5)
        imu_tf = transform(
            "mount/camera", "mount/imu", [0.0, 0.0, 0.0], [h, 0.0, 0.0, h]
        )
        native_tf.sendTransform([camera, cloud, world_odom, imu_tf])
        until(
            lambda: inputs.tf_buffer.can_transform("mount/camera", "mount/imu", Time())
        )
        state = sample()
        assert state is not None
        expected_height = 0.43 + 0.03 + 0.04 * c if measured_camera_height else 0.35
        assert state["qpos"][:7] == pytest.approx(
            [1.0, 2.0, expected_height, 1.0, 0.0, 0.0, 0.0]
        )
        assert state["qvel"][:6] == pytest.approx([0.2, 0.3, 0.0, 0.0, 0.0, 1.0])
        scene = {
            "bodies": [
                {"name": "world", "parent": 0},
                {"name": "quadruped", "parent": 0},
            ],
            "geoms": [],
        }
        display = scene_publisher(node, prefix="robot")
        display.publish(
            scene,
            [
                {
                    "body": 1,
                    "position": state["qpos"][:3],
                    "quaternion": state["qpos"][3:7],
                }
            ],
        )
        body = "robot/body_1_quadruped"
        until(lambda: inputs.tf_buffer.can_transform(body, "mount/cloud", Time()))
        result = inputs.tf_buffer.lookup_transform(
            body, "mount/cloud", Time()
        ).transform
        assert [
            result.translation.x,
            result.translation.y,
            result.translation.z,
        ] == pytest.approx([0.3 - 0.04 * s, 0.0, -0.03 - 0.04 * c])
        assert [
            result.rotation.w,
            result.rotation.x,
            result.rotation.y,
            result.rotation.z,
        ] == pytest.approx(mount)
        # Correcting the world frame must still preserve real body roll.
        body_roll = [math.cos(math.radians(10)), math.sin(math.radians(10)), 0.0, 0.0]
        tilted_camera = multiply(inverse(odom_rotation), multiply(body_roll, mount))
        tilted = sample(tilted_camera)
        assert tilted is not None
        assert tilted["qpos"][3:7] == pytest.approx(body_roll)
        frame = inputs.tf_buffer.lookup_transform(
            "mount/map", "robot/world", Time()
        ).transform
        assert [
            frame.rotation.w,
            frame.rotation.x,
            frame.rotation.y,
            frame.rotation.z,
        ] == pytest.approx([1.0, 0.0, 0.0, 0.0])
        assert frame.translation.z == pytest.approx(-expected_height)
        if measured_camera_height:
            center = inputs.tf_buffer.lookup_transform(
                "robot/world", "mount/cloud", Time()
            ).transform
            assert center.translation.z == pytest.approx(0.43)
            # Measured height establishes the floor once; it must not pin the
            # body at a constant height as odometry subsequently moves upward.
            rotate = importlib.import_module("catbot_sim.physical").rotate

            upward = rotate(inverse(odom_rotation), [0.0, 0.0, 0.1])
            camera_position[:] = [
                a + b for a, b in zip(camera_position, upward, strict=False)
            ]
            moved = sample()
            assert moved["qpos"][2] == pytest.approx(expected_height + 0.1)
            assert inputs.height == pytest.approx(expected_height)
    finally:
        node.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize("depth_delay", [0.0, 0.35])
def test_depth_floor_live_tracking_reset_and_obstruction_preserve_feedback(
    depth_delay,
):
    np = importlib.import_module("numpy")
    physical_inputs = importlib.import_module("catbot_sim.physical").PhysicalInputs
    camera_info = importlib.import_module("sensor_msgs.msg").CameraInfo
    image_cls = importlib.import_module("sensor_msgs.msg").Image
    trigger = importlib.import_module("std_srvs.srv").Trigger

    mapping = json.loads((FIXTURES / "contract.json").read_text())["mapping"]
    rclpy.init()
    node = rclpy.create_node(
        "depth_floor_test",
        parameter_overrides=[
            Parameter("estimate_ground_from_depth", value=True),
            Parameter("ground_obstruction_grace_seconds", value=0.5),
            Parameter("world_frame", value="depth/map"),
            Parameter("body_from_camera_wxyz", value=[0.0, 1.0, 0.0, 0.0]),
            Parameter("body_to_camera_xyz", value=[0.1, 0.0, 0.05]),
            Parameter("imu_includes_gravity", value=False),
        ],
    )
    node.lock = threading.Lock()
    inputs = physical_inputs(node, mapping)
    broadcaster = (
        TransformBroadcaster(node) if depth_delay else StaticTransformBroadcaster(node)
    )

    def spin_until(predicate):
        deadline = time.monotonic() + 3
        while not predicate() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.01)
        assert predicate()

    def sample(
        camera_z, distance, active=False, include_depth=True, delay=None, joint_age=0
    ):
        tf = TransformStamped()
        tf.header.stamp = node.get_clock().now().to_msg()
        tf.header.frame_id = "depth/map"
        tf.child_frame_id = "depth/optical"
        tf.transform.translation.x = 0.1
        tf.transform.translation.z = camera_z
        tf.transform.rotation.x = 1.0
        tf.transform.rotation.w = 0.0
        if depth_delay:
            # History brackets the delayed image but ends before the newest IMU.
            # Querying gravity at the latest IMU stamp would extrapolate forward.
            tf.header.stamp = Time(
                nanoseconds=node.get_clock().now().nanoseconds - 50_000_000
            ).to_msg()
            older = copy.deepcopy(tf)
            older.header.stamp = Time(
                nanoseconds=Time.from_msg(tf.header.stamp).nanoseconds - 400_000_000
            ).to_msg()
            broadcaster.sendTransform([older, tf])
        else:
            broadcaster.sendTransform(tf)
        spin_until(
            lambda: inputs.tf_buffer.can_transform("depth/map", "depth/optical", Time())
        )
        if depth_delay:
            spin_until(
                lambda: (
                    inputs.tf_buffer.lookup_transform(
                        "depth/map", "depth/optical", Time()
                    ).header.stamp
                    == tf.header.stamp
                )
            )
        # Wait for the replacement pose, not just the existing frame.
        spin_until(
            lambda: (
                abs(
                    inputs.tf_buffer.lookup_transform(
                        "depth/map", "depth/optical", Time()
                    ).transform.translation.z
                    - camera_z
                )
                < 1e-6
            )
        )
        stamp = node.get_clock().now().to_msg()
        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = "depth/optical"
        imu.linear_acceleration.z = -9.81
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = "depth/map"
        odom.child_frame_id = "depth/optical"
        odom.pose.pose.position.x = 0.1
        odom.pose.pose.position.z = camera_z
        odom.pose.pose.orientation.x = 1.0
        odom.pose.pose.orientation.w = 0.0
        joints = BodyKinematicState(
            stamp=Time(
                nanoseconds=Time.from_msg(stamp).nanoseconds - int(joint_age * 1e9)
            ).to_msg(),
            actuators=[
                ActuatorKinematicState(actuator_name=n, valid=True)
                for n in mapping["actuator_names"]
            ],
        )
        for key, msg in (("imu", imu), ("odom", odom), ("joints", joints)):
            inputs.receive(key, msg)
        inputs.receive(
            "supervisor",
            SupervisorStatus(
                stamp=stamp,
                mode="running" if active else "holding",
                orin_policy_active=active,
            ),
        )
        if include_depth:
            image = image_cls()
            delay = depth_delay if delay is None else delay
            image.header.stamp = Time(
                nanoseconds=node.get_clock().now().nanoseconds - int(delay * 1e9)
            ).to_msg()
            image.header.frame_id = "depth/optical"
            image.width = image.height = 128
            image.step = 512
            image.encoding = "32FC1"
            image.data = np.full((128, 128), distance, dtype="<f4").tobytes()
            info = camera_info()
            info.header.frame_id = image.header.frame_id
            # Calibration remains valid even when its publication time differs
            # from the processed image and the latest control telemetry.
            info.header.stamp = stamp
            info.width = info.height = 128
            info.p = [100.0, 0.0, 64.0, 0.0, 0.0, 100.0, 64.0, 0.0, 0.0, 0.0, 1.0, 0.0]
            inputs.receive("depth", image)
            inputs.receive("intrinsics", info)
        result = inputs.snapshot([0.0, 0.0, 0.0])
        if inputs.ground_future is not None:
            spin_until(inputs.ground_future.done)
            result = inputs.snapshot([0.0, 0.0, 0.0])
        return result

    def floor_z():
        spin_until(
            lambda: inputs.tf_buffer.can_transform("depth/map", "robot/world", Time())
        )
        spin_until(
            lambda: (
                abs(
                    inputs.tf_buffer.lookup_transform(
                        "depth/map", "robot/world", Time()
                    ).transform.translation.z
                    + inputs.height
                )
                < 1e-6
            )
        )
        return inputs.tf_buffer.lookup_transform(
            "depth/map", "robot/world", Time()
        ).transform.translation.z

    def verified(camera_z, distance, *, active=True):
        deadline = time.monotonic() + 7
        while time.monotonic() < deadline:
            sample(camera_z, distance, active=active)
            if (
                inputs.ground_tracker.status(time.monotonic())["state"] == "active"
                and abs(inputs.height - (distance - camera_z)) < 1e-6
            ):
                # Tracking can still be active on the previous floor while a
                # new fit is pending. Read feedback after the expected floor
                # has actually been verified, including timer-driven updates.
                return inputs.snapshot([0.0, 0.0, 0.0])
            # Keep synthetic telemetry fresh while the independent Ground tracker
            # timer runs. With 0.35 s capture delay, a 0.55 s source pause exceeds
            # the 0.75 s depth bound and correctly interrupts floor acquisition.
            time.sleep(0.05)
        pytest.fail(inputs.ground_detail)

    try:
        x, y = np.meshgrid(np.linspace(-0.3, 0.3, 20), np.linspace(-0.3, 0.3, 20))
        # Warm the isolated library before creating timestamped synthetic telemetry.
        inputs.ground_estimator.fit(
            np.column_stack((x.ravel(), y.ravel(), np.full(x.size, -0.4))),
            [0.0, 0.0, 1.0],
        )
        preview = sample(0.13, 0.43, active=True)
        assert preview["preview_only"]
        assert not inputs.ground_ready
        assert "Acquiring" in inputs.blocked_reason
        first = verified(0.13, 0.43)
        assert not first["preview_only"]
        assert inputs.blocked_reason is None
        assert first["qpos"][2] == pytest.approx(0.38, abs=1e-6)
        assert floor_z() == pytest.approx(-0.30, abs=1e-6)
        unsynced = sample(0.13, 0.43, joint_age=2177)
        assert unsynced["preview_only"]
        assert "Joint timestamp" in inputs.blocked_reason
        assert not sample(0.13, 0.43)["preview_only"]

        time.sleep(0.55)
        shifted = sample(-0.07, 0.43, active=True)
        assert not shifted["preview_only"]
        assert shifted["qpos"][2] == pytest.approx(0.18, abs=1e-6)
        corrected = verified(-0.07, 0.43)
        assert corrected["qpos"][2] == pytest.approx(0.38, abs=1e-6)
        assert floor_z() == pytest.approx(-0.5, abs=1e-6)

        client = node.create_client(trigger, "/camera/ground/reset")
        spin_until(client.service_is_ready)
        reset = client.call_async(trigger.Request())
        spin_until(reset.done)
        assert reset.result().success
        assert inputs.ground_ready
        assert inputs.height == pytest.approx(0.5)
        assert inputs.ground_tracker.status(time.monotonic())["state"] == "resetting"
        during_reset = sample(-0.07, 0.43, active=True)
        assert not during_reset["preview_only"]
        assert during_reset["qpos"][2] == pytest.approx(0.38, abs=1e-6)
        assert not verified(-0.07, 0.43)["preview_only"]

        time.sleep(0.55)
        invalid = sample(-0.07, float("nan"), active=True)
        assert not invalid["preview_only"]
        assert inputs.ground_ready
        time.sleep(0.55)
        sample(-0.07, float("nan"), active=True)
        status = inputs.ground_tracker.status(time.monotonic())
        assert status["state"] == "error"
        assert status["operator_cmd_overridden"]
        assert floor_z() == pytest.approx(-0.5, abs=1e-6)
        assert not verified(-0.07, 0.43)["preview_only"]
        time.sleep(0.55)
        expired = sample(-0.07, 0.43, delay=1.0)
        assert not expired["preview_only"]
        assert "stale" in inputs.ground_detail
        assert sample(-0.07, 0.43)["qpos"][2] == pytest.approx(0.38, abs=1e-6)
    finally:
        inputs.close()
        node.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize(
    ("scenario", "start_pi"),
    [("physical_orin", False), ("physical_orin", True)],
)
def test_orin_entrypoint(tmp_path, scenario, start_pi):
    simulation = scenario == "simulation_orin"
    profile_values = importlib.import_module("mapping_fixture").profile_values

    load_profile = importlib.import_module("catbot_description").load_profile
    profile_hash = importlib.import_module("catbot_description").profile_hash

    fixture = json.loads((FIXTURES / "contract.json").read_text())
    profile = load_profile(profile_values(fixture["mapping"]))
    mapping = tmp_path / "mapping.json"
    mapping.write_text(json.dumps(fixture["mapping"]))
    # Only the external workers are fake: launch and both adapter executables are real.
    (tmp_path / "pyproject.toml").touch()
    (tmp_path / "uv.lock").touch()
    (tmp_path / "run_worker.py").touch()
    (tmp_path / "config.json").write_text("{}")
    (tmp_path / "src/catbot_rollout").mkdir(parents=True)
    (tmp_path / "src/catbot_rollout/worker.py").touch()
    bundle = tmp_path / "bundle"
    bundle.mkdir()
    (bundle / "policy.json").write_text(json.dumps(fixture["metadata"]))
    sensors = tmp_path / "sys/class/thermal/thermal_zone0"
    sensors.mkdir(parents=True)
    (sensors / "temp").write_text("50000")
    command = [
        "ros2",
        "launch",
        "catbot_launcher",
        f"{scenario}.launch.py",
        "enable_camera:=false",
        # The fake worker has no saved robot geometry; calibration has its own
        # real depth/TF/service integration test.
        "enable_camera_calibration:=false",
        "enable_foxglove:=false",
        f"enable_diagnostics:={str(simulation).lower()}",
        "imu_topic:=/test/imu",
        "odom_topic:=/test/odom",
        "world_frame:=test/world",
        "imu_mount_from_tf:=false",
        "body_from_camera_wxyz:=[1.0,0.0,0.0,0.0]",
        "body_from_imu_wxyz:=[1.0,0.0,0.0,0.0]",
        "body_to_camera_xyz:=[0.0,0.0,0.0]",
        "camera_ground_height:=0.0",
        "estimate_ground_from_depth:=false",
        "orin_device:=cpu",
        "supervisor_git_commit:=test-commit",
        f"supervisor_resource_sys_root:={tmp_path / 'sys'}",
        "robot_description:=" + json.dumps(profile),
        f"policy_bundle:={bundle}",
        f"rollout_repository:={tmp_path}",
        f"run_directory:={tmp_path}",
        f"policy_worker_project:={tmp_path}",
        f"uv_executable:={FIXTURES / 'fake_worker.py'}",
        f"policy_uv_executable:={FIXTURES / 'fake_worker.py'}",
        "startup_timeout:=15.0",
        "policy_startup_timeout:=10.0",
    ]
    if scenario == "physical_orin" and not start_pi:
        command.append("start_pi:=false")
    # Exercise the real remote process/lease without connecting to hardware.
    ssh_marker = tmp_path / "ssh.json"
    bin_directory = tmp_path / "bin"
    bin_directory.mkdir()
    ssh = bin_directory / "ssh"
    ssh.write_text(
        "#!/usr/bin/python3\n"
        "import json, signal, sys\n"
        "from pathlib import Path\n"
        f"Path({str(ssh_marker)!r}).write_text(json.dumps(sys.argv))\n"
        "signal.signal(signal.SIGINT, lambda *_: sys.exit(0))\n"
        "signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))\n"
        "for line in sys.stdin:\n    pass\n"
    )
    ssh.chmod(0o755)
    launch_environment = {
        **os.environ,
        "PATH": str(bin_directory) + ":" + os.environ["PATH"],
    }
    log = tmp_path / "launch.log"
    rclpy.init()
    node = rclpy.create_node("scenario_test_probe")
    contracts, actions, diagnostics = [], [], []
    policy_actions = []
    metrics, readiness = [], []
    heartbeats, telemetry = [], []
    node.create_subscription(
        OrinHeartbeat, "/orin/supervisor/heartbeat", heartbeats.append, 1
    )
    node.create_subscription(
        OrinTelemetry, "/orin/supervisor/telemetry", telemetry.append, 1
    )
    sequence = [0]
    standby_since = None
    saw_standby = False

    def probe():
        sequence[0] += 1
        probes.publish(UInt64(data=sequence[0]))

    def clock(message):
        stamp = node.get_clock().now().to_msg()
        replies.publish(
            ClockReply(
                id=message.id,
                origin_stamp=message.stamp,
                received_stamp=stamp,
                reply_stamp=node.get_clock().now().to_msg(),
            )
        )

    def accept(message):
        policy_actions.append(message)
        positions.publish(message.command)
        acknowledgements.publish(
            PolicyActionAck(
                session=message.session, sequence=message.sequence, forwarded=True
            )
        )

    if not simulation:
        # Only hardware scenarios have an external Pi protocol peer.
        probes = node.create_publisher(UInt64, "/orin/supervisor/probe", 1)
        replies = node.create_publisher(ClockReply, "/rpi/supervisor/clock_reply", 1)
        acknowledgements = node.create_publisher(
            PolicyActionAck, "/rpi/supervisor/action_ack", 1
        )
        positions = node.create_publisher(
            ActuatorPositionCommand, "/body/control/position", 1
        )
        node.create_timer(0.1, probe)
        node.create_subscription(ClockProbe, "/orin/supervisor/clock_probe", clock, 1)
        node.create_subscription(PolicyAction, "/orin/policy/action", accept, 1)
        job = node.create_client(SupervisorJob, "/orin/supervisor/job")
        status = node.create_client(GetSupervisorStatus, "/orin/supervisor/get_status")
        imu = node.create_publisher(Imu, "/test/imu", 1)
        odom = node.create_publisher(Odometry, "/test/odom", 1)
        joints = node.create_publisher(BodyKinematicState, "/body/state/position", 1)
        pi_status = node.create_publisher(SupervisorStatus, "/rpi/supervisor/status", 1)
        profile_pub = node.create_publisher(
            String,
            "/body/description",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        measured = [
            offset if i % 3 == 2 else 0.0
            for i, offset in enumerate(fixture["mapping"]["offsets_degrees"])
        ]

        def ready_status():
            profile_pub.publish(String(data=profile_hash(profile)))
            pi_status.publish(
                SupervisorStatus(
                    mode="holding",
                    hardware_ready=True,
                    actuator_positions=[
                        ActuatorKinematicState(
                            actuator_name=name, valid=True, position_degrees=value
                        )
                        for name, value in zip(
                            fixture["mapping"]["actuator_names"], measured, strict=False
                        )
                    ],
                )
            )

        node.create_timer(0.05, ready_status)
        effective_commands = []
        node.create_subscription(
            Twist, "/policy/effective_cmd_vel", effective_commands.append, 1
        )
        operator_cmd = node.create_publisher(Twist, "/policy/cmd_vel", 1)

        def sensors():
            # The fake Pi must have both action/ack directions discovered before
            # supplying feedback that can initiate the first supervised action.
            # Otherwise a startup packet can be lost before the ack reader joins.
            if (
                not acknowledgements.get_subscription_count()
                or not node.count_publishers("/orin/policy/action")
            ):
                return
            stamp = node.get_clock().now().to_msg()
            inertial = Imu()
            inertial.header.stamp = stamp
            imu.publish(inertial)
            pose = Odometry()
            pose.header.stamp = stamp
            pose.header.frame_id = "test/world"
            pose.pose.pose.orientation.w = 1.0
            odom.publish(pose)
            joints.publish(
                BodyKinematicState(
                    stamp=stamp,
                    actuators=[
                        ActuatorKinematicState(
                            actuator_name=name, valid=True, position_degrees=value
                        )
                        for name, value in zip(
                            fixture["mapping"]["actuator_names"], measured, strict=False
                        )
                    ],
                )
            )

        node.create_timer(0.05, sensors)
    if simulation:
        job = node.create_client(SupervisorJob, "/orin/supervisor/job")
        status = node.create_client(GetSupervisorStatus, "/orin/supervisor/get_status")
        run = node.create_client(Trigger, "/rpi/supervisor/run")
    run_future = None
    start_future = None
    node.create_subscription(PolicyMetrics, "/policy/metrics", metrics.append, 1)
    node.create_subscription(
        PolicyReady,
        "/orin/policy/ready",
        readiness.append,
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    node.create_subscription(DiagnosticArray, "/diagnostics", diagnostics.append, 10)
    node.create_subscription(
        String,
        "/policy/contract",
        contracts.append,
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    node.create_subscription(
        ActuatorPositionCommand, "/body/control/position", actions.append, 1
    )
    process = None
    try:
        with log.open("w") as output:
            process = start_process(
                command,
                stdout=output,
                stderr=subprocess.STDOUT,
                start_new_session=True,
                env=launch_environment,
            )
            deadline = time.monotonic() + 25
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
                names = node.get_node_names()
                if (
                    start_future is None
                    and heartbeats
                    # Simulation has no hardware preflight to pass; its
                    # heartbeat in standby is the start signal there.
                    and (simulation or heartbeats[-1].preflight_passed)
                    and job.service_is_ready()
                ):
                    assert not actions
                    assert "catbot_policy" not in names
                    assert not heartbeats[-1].policy_active
                    assert not heartbeats[-1].degraded
                    if standby_since is None:
                        standby_since = time.monotonic()
                    if time.monotonic() - standby_since >= 0.3:
                        saw_standby = True
                        start_future = job.call_async(
                            SupervisorJob.Request(name="policy", operation="start")
                        )
                if start_future is not None and start_future.done():
                    assert start_future.result().success, start_future.result().message
                    if simulation and run_future is None and run.service_is_ready():
                        run_future = run.call_async(Trigger.Request())
                if run_future is not None and run_future.done():
                    assert run_future.result().success, run_future.result().message
                if (
                    contracts
                    and actions
                    and metrics
                    and readiness
                    and readiness[-1].ready
                    and {"catbot_sim", "catbot_policy"} <= set(names)
                    and (
                        not simulation
                        or (
                            diagnostics
                            and all(
                                s.level == DiagnosticStatus.OK
                                for s in diagnostics[-1].status
                            )
                        )
                    )
                ):
                    break
                assert process.poll() is None, log.read_text()
            assert contracts, log.read_text()
            assert actions, log.read_text()
            assert ssh_marker.exists() is start_pi, log.read_text()
            assert readiness[-1].ready
            assert readiness[-1].verified
            assert readiness[-1].bundle_id == fixture["metadata"]["policy_sha256"]
            if simulation:
                assert "simulation_supervisor" in node.get_node_names()
                assert saw_standby
                assert heartbeats
                assert not telemetry
                assert not heartbeats[-1].preflight_passed
                assert "unavailable" in heartbeats[-1].preflight_reason
            else:
                assert saw_standby, (
                    "Hardware launch did not wait for an explicit policy start request"
                )
                assert heartbeats[-1].policy_ready
                assert heartbeats[-1].policy_verified
                assert heartbeats[-1].bundle_id == fixture["metadata"]["policy_sha256"]
                assert telemetry
                assert telemetry[-1].scenario == scenario
                assert telemetry[-1].bundle_id == fixture["metadata"]["policy_sha256"]
                assert telemetry[-1].run_id
                assert telemetry[-1].git_commit == "test-commit"
                query = status.call_async(GetSupervisorStatus.Request(name="policy"))
                deadline = time.monotonic() + 3
                while not query.done() and time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.02)
                assert query.done()
                assert query.result().success
                state = json.loads(query.result().status_json)
                assert state["version"] == 1
                assert state["policy"]["verified"]
                assert any(
                    info.node_name == "catbot_policy"
                    for info in node.get_subscriptions_info_by_topic(
                        "/policy/effective_cmd_vel"
                    )
                )
                requested = Twist()
                requested.linear.x = 0.25
                operator_cmd.publish(requested)
                deadline = time.monotonic() + 2
                while (
                    not effective_commands
                    or effective_commands[-1].linear.x
                    != pytest.approx(0.25, rel=0, abs=0)
                ) and time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.02)
                assert effective_commands
                assert effective_commands[-1].linear.x == pytest.approx(
                    0.25, rel=0, abs=0
                )
            assert metrics, log.read_text()
            assert metrics[-1].published_hz > 0, log.read_text()
            assert metrics[-1].sample_count > 0
            assert metrics[-1].control_interval_ms == pytest.approx(
                fixture["metadata"]["policy_contract"]["control_timestep"] * 1000
            )
            assert {"catbot_sim", "catbot_policy"} <= set(node.get_node_names())
            if simulation:
                assert diagnostics, log.read_text()
                assert {s.name for s in diagnostics[-1].status} == {
                    "catbot/body/joints",
                    "catbot/policy/feedback",
                    "catbot/policy/output",
                }
                assert all(
                    s.level == DiagnosticStatus.OK for s in diagnostics[-1].status
                )
            contract = json.loads(contracts[-1].data)
            assert contract["policy_contract"] == fixture["metadata"]["policy_contract"]
            if not simulation:
                holds = [action for action in policy_actions if action.startup_hold]
                assert holds, "No measured-pose startup hold was acknowledged"
                # The fake physics worker supplies fixed feedback instead of
                # simulating the separately injected sensor pose.
                held_feedback = [
                    math.degrees(angle) * sign + offset
                    for angle, sign, offset in zip(
                        fixture["feedback"]["joint_positions"],
                        fixture["mapping"]["signs"],
                        fixture["mapping"]["offsets_degrees"],
                        strict=False,
                    )
                ]
                assert list(holds[0].command.positions_degrees) == pytest.approx(
                    held_feedback
                )
                # The fake Policy worker now sends its ordinary demand after
                # the hold acknowledgement; there is no activation-rate field
                # that substitutes a startup-only target for the whole episode.
                deadline = time.monotonic() + 2
                while time.monotonic() < deadline:
                    if any(
                        not action.startup_hold for action in policy_actions
                    ) and list(actions[-1].positions_degrees) == pytest.approx(
                        fixture["degrees"]
                    ):
                        break
                    rclpy.spin_once(node, timeout_sec=0.02)
                assert any(not action.startup_hold for action in policy_actions)
            assert list(actions[-1].positions_degrees) == pytest.approx(
                fixture["degrees"]
            )

    finally:
        try:
            if process is not None:
                with contextlib.suppress(ProcessLookupError):
                    os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=12)
                except subprocess.TimeoutExpired:
                    with contextlib.suppress(ProcessLookupError):
                        os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=3)
        finally:
            node.destroy_node()
            rclpy.shutdown()


def test_physical_snapshot_aligns_delayed_odometry_without_relaxing_freshness():
    stamp_cls = importlib.import_module("builtin_interfaces.msg").Time
    physical_inputs = importlib.import_module("catbot_sim.physical").PhysicalInputs

    rclpy.init()
    node = rclpy.create_node("test_delayed_sensor_pairing")
    node.lock = threading.Lock()
    try:
        inputs = physical_inputs(
            node, {"actuator_names": ["flf"], "signs": [1], "offsets_degrees": [0]}
        )
        now = node.get_clock().now().nanoseconds
        captured = now - 150_000_000

        def stamp(value):
            return stamp_cls(sec=value // 1_000_000_000, nanosec=value % 1_000_000_000)

        imu, odom = Imu(), Odometry()
        imu.header.stamp = odom.header.stamp = stamp(captured)
        odom.header.frame_id, odom.child_frame_id = "odom", "camera"
        odom.pose.pose.orientation.w = 1.0
        joints = BodyKinematicState(
            stamp=stamp(captured),
            actuators=[
                ActuatorKinematicState(
                    actuator_name="flf", valid=True, position_degrees=2.0
                )
            ],
        )
        for name, message in (("imu", imu), ("joints", joints), ("odom", odom)):
            inputs.receive(name, message)
        newer_imu = Imu()
        newer_imu.header.stamp = stamp(now)
        inputs.receive("imu", newer_imu)
        inputs.receive(
            "joints",
            BodyKinematicState(
                stamp=stamp(now),
                actuators=[
                    ActuatorKinematicState(
                        actuator_name="flf", valid=True, position_degrees=10.0
                    )
                ],
            ),
        )
        result = inputs.snapshot([0.0, 0.0, 0.0])
        assert result is not None
        assert not result["preview_only"]
        assert result["qpos"][-1] == pytest.approx(math.radians(2))
        odom.header.stamp = stamp(now - 1_000_000_000)
        inputs.receive("odom", odom)
        assert inputs.snapshot([0.0, 0.0, 0.0]) is None
    finally:
        node.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize("use_profile", [False, True])
def test_simulation_orin_entrypoint(tmp_path, use_profile):
    profile_values = importlib.import_module("mapping_fixture").profile_values

    load_profile = importlib.import_module("catbot_description").load_profile

    fixture = json.loads((FIXTURES / "contract.json").read_text())
    profile = load_profile(profile_values(fixture["mapping"])) if use_profile else None
    if profile:
        owned = load_profile(PROJECT_ROOT_DIR / "src/catbot_launcher/config/robot.json")
        profile = load_profile(
            {
                **profile,
                "schema_version": 3,
                "model": owned["model"],
                "world": owned["world"],
            }
        )
    mapping = tmp_path / "mapping.json"
    mapping.write_text(json.dumps(fixture["mapping"]))
    # Only the external workers are fake: launch and both adapter executables are real.
    (tmp_path / "pyproject.toml").touch()
    (tmp_path / "uv.lock").touch()
    (tmp_path / "run_worker.py").touch()
    (tmp_path / "config.json").write_text("{}")
    (tmp_path / "src/catbot_rollout").mkdir(parents=True)
    (tmp_path / "src/catbot_rollout/worker.py").touch()
    bundle = tmp_path / "bundle"
    bundle.mkdir()
    (bundle / "policy.json").write_text(json.dumps(fixture["metadata"]))
    sensors = tmp_path / "sys/class/thermal/thermal_zone0"
    sensors.mkdir(parents=True)
    (sensors / "temp").write_text("50000")
    command = [
        "ros2",
        "launch",
        "catbot_launcher",
        "simulation_orin.launch.py",
        "enable_camera:=false",
        "enable_foxglove:=false",
        "orin_device:=cpu",
        "supervisor_git_commit:=test-commit",
        f"supervisor_resource_sys_root:={tmp_path / 'sys'}",
        "robot_description:=" + json.dumps(profile)
        if profile
        else f"mapping_file:={mapping}",
        f"policy_bundle:={bundle}",
        f"rollout_repository:={tmp_path}",
        f"run_directory:={tmp_path}",
        f"policy_worker_project:={tmp_path}",
        f"uv_executable:={FIXTURES / 'fake_worker.py'}",
        f"policy_uv_executable:={FIXTURES / 'fake_worker.py'}",
        "startup_timeout:=15.0",
        "policy_startup_timeout:=10.0",
    ]
    log = tmp_path / "launch.log"
    rclpy.init()
    node = rclpy.create_node("scenario_test_probe")
    contracts, actions, diagnostics = [], [], []
    metrics, models, simulation_states = [], [], []
    marker_array = importlib.import_module("visualization_msgs.msg").MarkerArray

    node.create_subscription(
        marker_array,
        "/body/model",
        models.append,
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    node.create_subscription(
        SupervisorStatus, "/rpi/supervisor/status", simulation_states.append, 1
    )
    run = node.create_client(Trigger, "/rpi/supervisor/run")
    run_future = None
    standby_since = None
    node.create_subscription(PolicyMetrics, "/policy/metrics", metrics.append, 1)
    node.create_subscription(DiagnosticArray, "/diagnostics", diagnostics.append, 10)
    node.create_subscription(
        String,
        "/policy/contract",
        contracts.append,
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    node.create_subscription(
        ActuatorPositionCommand, "/body/control/position", actions.append, 1
    )
    process = None
    try:
        with log.open("w") as output:
            process = start_process(
                command, stdout=output, stderr=subprocess.STDOUT, start_new_session=True
            )
            deadline = time.monotonic() + 25
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
                names = node.get_node_names()
                if (
                    run_future is None
                    and contracts
                    and models
                    and run.service_is_ready()
                ):
                    assert not actions
                    assert "catbot_policy" not in names
                    assert models[-1].markers[0].header.frame_id == "robot/world"
                    if standby_since is None:
                        standby_since = time.monotonic()
                    if time.monotonic() - standby_since > 0.5:
                        run_future = run.call_async(Trigger.Request())
                if run_future is not None and run_future.done():
                    assert run_future.result().success, run_future.result().message
                if (
                    contracts
                    and actions
                    and metrics
                    and diagnostics
                    and all(
                        s.level == DiagnosticStatus.OK for s in diagnostics[-1].status
                    )
                    and {
                        "catbot_sim",
                        "catbot_policy",
                        "catbot_diagnostics",
                    }
                    <= set(names)
                ):
                    break
                assert process.poll() is None, log.read_text()
            assert contracts, log.read_text()
            assert actions, log.read_text()
            assert "orin_supervisor" not in node.get_node_names()
            assert "/orin/supervisor/job" in dict(node.get_service_names_and_types())
            assert simulation_states
            assert not simulation_states[-1].hardware_ready
            assert "simulation_supervisor" in node.get_node_names()
            assert metrics, log.read_text()
            assert metrics[-1].published_hz > 0, log.read_text()
            assert metrics[-1].sample_count > 0
            assert metrics[-1].control_interval_ms == pytest.approx(
                fixture["metadata"]["policy_contract"]["control_timestep"] * 1000
            )
            assert diagnostics, log.read_text()
            assert {"catbot_sim", "catbot_policy"} <= set(node.get_node_names())
            assert {s.name for s in diagnostics[-1].status} == {
                "catbot/body/joints",
                "catbot/policy/feedback",
                "catbot/policy/output",
            }
            assert all(s.level == DiagnosticStatus.OK for s in diagnostics[-1].status)
            contract = json.loads(contracts[-1].data)
            if profile:
                profile_hash = importlib.import_module(
                    "catbot_description"
                ).profile_hash
                to_mapping = importlib.import_module("catbot_description").to_mapping

                assert contract["robot_profile_sha256"] == profile_hash(profile)
                assert contract["mapping"] == to_mapping(profile)
                assert (
                    contract["source_model_sha256"]
                    == fixture["metadata"]["model_sha256"]
                )
                assert contract["version"] == 2
            assert contract["policy_contract"] == fixture["metadata"]["policy_contract"]
            assert list(actions[-1].positions_degrees) == pytest.approx(
                fixture["degrees"]
            )

            def call(service, kind=Trigger, request=None):
                client = node.create_client(kind, service)
                assert client.wait_for_service(timeout_sec=3), service
                future = client.call_async(request or kind.Request())
                limit = time.monotonic() + 10
                while not future.done() and time.monotonic() < limit:
                    rclpy.spin_once(node, timeout_sec=0.02)
                assert future.done(), service
                return future.result()

            def wait_mode(mode):
                limit = time.monotonic() + 5
                while time.monotonic() < limit:
                    rclpy.spin_once(node, timeout_sec=0.05)
                    if simulation_states and simulation_states[-1].mode == mode:
                        return
                pytest.fail(
                    f"Expected {mode}: "
                    f"{simulation_states[-1] if simulation_states else log.read_text()}"
                )

            def assert_held():
                # Drain already queued targets, then prove none are forwarded
                # while the bridge and model publisher remain alive.
                until = time.monotonic() + 0.2
                while time.monotonic() < until:
                    rclpy.spin_once(node, timeout_sec=0.02)
                count = len(actions)
                model_count = len(models)
                until = time.monotonic() + 1.2
                while time.monotonic() < until:
                    rclpy.spin_once(node, timeout_sec=0.02)
                    assert process.poll() is None, log.read_text()
                assert len(actions) == count
                assert len(models) > model_count

            assert call("/rpi/supervisor/idle").success
            wait_mode("holding")
            assert_held()
            assert call("/rpi/supervisor/policy_stop").success
            wait_mode("holding")
            assert_held()
            assert call("/rpi/supervisor/run").success
            wait_mode("running")
            query = call("/orin/supervisor/get_status", GetSupervisorStatus)
            pid = json.loads(query.status_json)["jobs"]["policy"]["pid"]
            os.kill(pid, signal.SIGKILL)
            wait_mode("fault")
            assert_held()
            assert not call("/rpi/supervisor/run").success
            assert call("/rpi/supervisor/recover").success
            wait_mode("holding")
            assert call("/rpi/supervisor/run").success
            wait_mode("running")
    finally:
        try:
            if process is not None:
                with contextlib.suppress(ProcessLookupError):
                    os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=12)
                except subprocess.TimeoutExpired:
                    with contextlib.suppress(ProcessLookupError):
                        os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=3)
        finally:
            node.destroy_node()
            rclpy.shutdown()
