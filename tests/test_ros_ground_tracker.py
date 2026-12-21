"""Live Ground tracker behavior through ROS sensors, status, cmd and reset."""

import json
import time
from itertools import pairwise
from pathlib import Path

import numpy as np
import pytest
import rclpy
from catbot_sim.bridge import Bridge
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Log
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, Imu
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import StaticTransformBroadcaster

from catbot_interfaces.msg import (
    ActuatorKinematicState,
    BodyKinematicState,
    PolicyFeedback,
)

pytestmark = pytest.mark.ros
PROJECT_ROOT_DIR = Path(__file__).resolve().parents[1]
FIXTURES = PROJECT_ROOT_DIR / "external/Catbot/tests/fixtures"


def test_reset_and_obstruction_gate_cmd_without_interrupting_feedback(tmp_path):
    fixture = json.loads((FIXTURES / "contract.json").read_text())
    (tmp_path / "pyproject.toml").touch()
    (tmp_path / "src/catbot_rollout").mkdir(parents=True)
    (tmp_path / "src/catbot_rollout/worker.py").touch()
    mapping = tmp_path / "mapping.json"
    mapping.write_text(json.dumps(fixture["mapping"]))
    parameters = {
        "backend": "hardware",
        "rollout_repository": str(tmp_path),
        "run_directory": str(tmp_path),
        "mapping_file": str(mapping),
        "uv_executable": str(FIXTURES / "fake_worker.py"),
        "worker_sync": False,
        "estimate_ground_from_depth": True,
        "imu_includes_gravity": False,
        "world_frame": "ground_test/map",
        "body_from_camera_wxyz": [0.0, 1.0, 0.0, 0.0],
        "ground_reacquire_samples": 3,
        "ground_reacquire_seconds": 0.6,
        "ground_repeat_verification_seconds": 1.2,
        "ground_obstruction_grace_seconds": 0.4,
        "ground_depth_timeout": 2.0,
        "sensor_timeout": 0.5,
    }
    args = ["--ros-args"]
    for name, value in parameters.items():
        args.extend(["-p", name + ":=" + json.dumps(value)])
    rclpy.init(args=args)
    bridge = None
    observer = rclpy.create_node("ground_tracker_observer", use_global_arguments=False)
    executor = SingleThreadedExecutor()
    executor.add_node(observer)
    sensor_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    reports, effective, feedback, references, logs = [], [], [], [], []
    observer.create_subscription(
        String,
        "/camera/ground/status",
        lambda msg: reports.append(json.loads(msg.data)),
        retained,
    )
    observer.create_subscription(
        Twist,
        "/policy/effective_cmd_vel",
        lambda msg: effective.append(msg.linear.x),
        10,
    )
    observer.create_subscription(
        PolicyFeedback,
        "/policy/feedback",
        lambda msg: feedback.append(time.monotonic()),
        sensor_qos,
    )
    observer.create_subscription(
        PoseStamped,
        "/camera/ground/reference",
        lambda msg: references.append(msg.pose.position.z),
        10,
    )
    observer.create_subscription(Log, "/rosout", logs.append, 100)
    publishers = {
        "imu": observer.create_publisher(Imu, "/zed/zed_node/imu/data", sensor_qos),
        "odom": observer.create_publisher(Odometry, "/zed/zed_node/odom", sensor_qos),
        "joints": observer.create_publisher(
            BodyKinematicState, "/body/state/position", sensor_qos
        ),
        "depth": observer.create_publisher(
            Image, "/zed/zed_node/depth/depth_registered", sensor_qos
        ),
        "info": observer.create_publisher(
            CameraInfo, "/zed/zed_node/depth/camera_info", sensor_qos
        ),
    }
    command = observer.create_publisher(Twist, "/policy/cmd_vel", 10)
    reset = observer.create_client(Trigger, "/camera/ground/reset")
    broadcaster = StaticTransformBroadcaster(observer)
    transform = TransformStamped()
    transform.header.frame_id, transform.child_frame_id = (
        "ground_test/map",
        "ground_test/optical",
    )
    transform.transform.rotation.x = 1.0
    transform.transform.rotation.w = 0.0
    distance, frozen_stamp, last_sensor_send = 0.4, None, 0.0

    def sensors():
        stamp = observer.get_clock().now().to_msg()
        transform.header.stamp = stamp
        broadcaster.sendTransform(transform)
        imu = Imu()
        imu.header.stamp, imu.header.frame_id = stamp, "ground_test/optical"
        imu.linear_acceleration.z = -9.81
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = (
            stamp,
            "ground_test/map",
            "ground_test/optical",
        )
        odom.pose.pose.orientation.x = 1.0
        odom.pose.pose.orientation.w = 0.0
        joints = BodyKinematicState(
            stamp=stamp,
            actuators=[
                ActuatorKinematicState(actuator_name=name, valid=True)
                for name in fixture["mapping"]["actuator_names"]
            ],
        )
        image = Image()
        image.header.stamp, image.header.frame_id = (
            frozen_stamp or stamp,
            "ground_test/optical",
        )
        image.width = image.height = 128
        image.step, image.encoding = 512, "32FC1"
        image.data = np.full((128, 128), distance, dtype="<f4").tobytes()
        info = CameraInfo()
        info.header = image.header
        info.width = info.height = 128
        info.p = [100.0, 0.0, 64.0, 0.0, 0.0, 100.0, 64.0, 0.0, 0.0, 0.0, 1.0, 0.0]
        for name, message in (
            ("imu", imu),
            ("odom", odom),
            ("joints", joints),
            ("depth", image),
            ("info", info),
        ):
            publishers[name].publish(message)

    def until(predicate, timeout=12):
        nonlocal last_sensor_send
        deadline = time.monotonic() + timeout
        while not predicate() and time.monotonic() < deadline:
            if time.monotonic() - last_sensor_send >= 0.02:
                sensors()
                last_sensor_send = time.monotonic()
            executor.spin_once(timeout_sec=0.01)
        assert predicate(), {
            "status": reports[-1:],
            "logs": [(msg.name, msg.level, msg.msg) for msg in logs],
        }

    def for_seconds(seconds):
        deadline = time.monotonic() + seconds
        until(lambda: time.monotonic() >= deadline)

    def active():
        return (
            reports
            and reports[-1]["state"] == "active"
            and not reports[-1]["operator_cmd_overridden"]
        )

    def send_cmd(value):
        message = Twist()
        message.linear.x = value
        command.publish(message)

    try:
        bridge = Bridge()
        executor.add_node(bridge)
        until(lambda: active() and feedback and references)
        assert references[-1] == pytest.approx(-0.4, abs=1e-6)
        until(lambda: command.get_subscription_count() > 0 and reset.service_is_ready())
        send_cmd(0.3)
        until(lambda: effective and effective[-1] == pytest.approx(0.3))
        feedback_start = len(feedback)

        # A fresh receipt of a pre-reset image cannot count as new floor evidence.
        frozen_stamp = observer.get_clock().now().to_msg()
        request = reset.call_async(Trigger.Request())
        until(request.done)
        assert request.result().success
        until(lambda: reports[-1]["state"] == "resetting" and effective[-1] == 0)
        send_cmd(0.7)
        for_seconds(1.3)
        assert reports[-1]["state"] == "resetting"
        assert reports[-1]["ground_world_z"] == pytest.approx(-0.4, abs=1e-6)
        assert reports[-1]["using_previous_correction"]
        assert effective[-1] == 0
        assert len(feedback) > feedback_start + 10
        frozen_stamp = None
        until(active)
        for_seconds(0.1)
        assert effective[-1] == 0  # Input received during override was discarded.
        send_cmd(0.2)
        until(lambda: effective[-1] == pytest.approx(0.2))

        logs.clear()
        distance = float("nan")
        until(lambda: reports[-1]["state"] == "error")
        until(
            lambda: any(msg.level == 40 and "Ground tracker" in msg.msg for msg in logs)
        )
        assert reports[-1]["operator_cmd_overridden"]
        assert effective[-1] == 0
        assert reports[-1]["ground_world_z"] == pytest.approx(-0.4, abs=1e-6)
        for_seconds(0.6)
        episode_logs = [
            msg for msg in logs if "Ground tracker" in msg.msg and msg.level >= 30
        ]
        assert [msg.level for msg in episode_logs] == [30, 40]
        distance = 0.4
        until(active)
        assert effective[-1] == 0
        assert len(reports[-1]["error"]) == 0
        send_cmd(-0.2)
        until(lambda: effective[-1] == pytest.approx(-0.2))
        assert references[-1] == pytest.approx(-0.4, abs=1e-6)
        # At 50 Hz, a 0.5 s gap would exceed the normal sensor timeout.
        live_feedback = feedback[feedback_start:]
        assert len(live_feedback) > 50
        assert max(b - a for a, b in pairwise(live_feedback)) < 0.5
    finally:
        if bridge is not None:
            bridge.close()
            executor.remove_node(bridge)
            bridge.destroy_node()
        executor.shutdown()
        observer.destroy_node()
        rclpy.shutdown()
