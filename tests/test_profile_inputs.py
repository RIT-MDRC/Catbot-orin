"""Configured sensor lever arms and joint mappings affect measured feedback."""

import importlib.util
import math
import sys
import threading
from pathlib import Path
from types import ModuleType
from types import SimpleNamespace as S
from unittest.mock import Mock

import pytest
from mapping_fixture import profile_values

from catbot_description import load_profile, to_mapping

PROJECT_ROOT_DIR = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize("offset", [[0.2, 0.1, 0.05], [-0.1, 0.3, 0.08]])
def test_profile_transforms_camera_pose_velocity_and_joint_feedback(
    monkeypatch, offset
):
    for name, members in {
        "geometry_msgs.msg": {
            "PoseStamped": Mock(),
            "TransformStamped": Mock(),
            "Vector3Stamped": Mock(),
        },
        "nav_msgs.msg": {"Odometry": object},
        "rclpy.duration": {"Duration": Mock()},
        "rclpy.qos": {
            "qos_profile_sensor_data": object(),
            "QoSProfile": Mock(),
            "DurabilityPolicy": Mock(),
            "ReliabilityPolicy": Mock(),
        },
        "rclpy.time": {"Time": Mock()},
        "sensor_msgs.msg": {"Imu": object, "CameraInfo": object, "Image": object},
        "std_msgs.msg": {"UInt8MultiArray": object, "String": Mock()},
        "std_srvs.srv": {"Trigger": Mock()},
        "tf2_ros": {
            "StaticTransformBroadcaster": Mock(),
            "Buffer": Mock(),
            "ExtrapolationException": RuntimeError,
            "TransformListener": Mock(),
            "TransformException": RuntimeError,
        },
        "catbot_interfaces.msg": {
            "BodyKinematicState": object,
            "SupervisorStatus": Mock(),
        },
    }.items():
        module = ModuleType(name)
        module.__dict__.update(members)
        monkeypatch.setitem(sys.modules, name, module)
    path = PROJECT_ROOT_DIR / "src/catbot_sim/catbot_sim/physical.py"
    spec = importlib.util.spec_from_file_location("profile_physical_test", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module.time, "monotonic", lambda: 100.0)
    design = profile_values()
    design["sensors"]["body_to_camera_xyz"] = offset
    for joint in design["joints"].values():
        joint.update(model_sign=-1, model_offset_deg=13)
    profile = load_profile(design)
    node = S(
        lock=threading.Lock(),
        create_publisher=Mock(),
        create_subscription=Mock(),
        declare_parameter=Mock(
            side_effect=lambda name, default: S(
                value={"ground_height_offset": 0.35}.get(name, default)
            )
        ),
        get_logger=Mock(),
        get_clock=lambda: S(now=lambda: S(nanoseconds=100_000_000_000)),
    )
    inputs = module.PhysicalInputs(node, to_mapping(profile), profile["sensors"])
    stamp = S(sec=100, nanosec=0)

    def vector(values):
        return S(x=values[0], y=values[1], z=values[2])

    inputs.receive(
        "imu",
        S(
            header=S(stamp=stamp),
            angular_velocity_covariance=[0],
            angular_velocity=vector([0, 0, 1]),
            linear_acceleration_covariance=[-1],
        ),
    )
    inputs.receive(
        "odom",
        S(
            header=S(stamp=stamp, frame_id="odom"),
            pose=S(
                covariance=[0],
                pose=S(
                    orientation=S(w=1, x=0, y=0, z=0),
                    position=vector([1 + offset[0], offset[1], 0.5 + offset[2]]),
                ),
            ),
            twist=S(covariance=[0], twist=S(linear=vector([-offset[1], offset[0], 0]))),
        ),
    )
    inputs.receive(
        "joints",
        S(
            stamp=stamp,
            actuators=[
                S(
                    actuator_name=name,
                    valid=True,
                    position_degrees=3,
                    velocity_degrees_per_second=-5,
                )
                for name in to_mapping(profile)["actuator_names"]
            ],
        ),
    )
    state = inputs.snapshot([0.1, 0.2, 0.3])
    assert state["qpos"][:3] == pytest.approx([1, 0, 0.85])
    assert state["qpos"][7:] == pytest.approx([math.radians(10)] * 12)
    assert state["qvel"][:3] == pytest.approx([0, 0, 0], abs=1e-12)
    assert state["qvel"][6:] == pytest.approx([math.radians(5)] * 12)
    assert state["command"] == [0.1, 0.2, 0.3]
    assert not set(profile["sensors"]) & {
        call.args[0] for call in node.declare_parameter.call_args_list
    }
