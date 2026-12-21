"""Asynchronous depth/reset integration with ROS boundaries doubled."""

import importlib.util
import json
import sys
import threading
from concurrent.futures import Future
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock

import pytest
from catbot_sim.ground import GroundTracker

PROJECT_ROOT_DIR = Path(__file__).resolve().parents[1]


def pose():
    return SimpleNamespace(
        header=SimpleNamespace(),
        pose=SimpleNamespace(position=SimpleNamespace(), orientation=SimpleNamespace()),
    )


class FutureExtrapolationError(RuntimeError):
    pass


@pytest.fixture
def inputs(monkeypatch):
    def module(name, **members):
        value = ModuleType(name)
        value.__dict__.update(members)
        monkeypatch.setitem(sys.modules, name, value)

    module(
        "geometry_msgs.msg",
        PoseStamped=pose,
        TransformStamped=Mock(),
        Vector3Stamped=Mock(),
    )
    module("nav_msgs.msg", Odometry=Mock())
    module("sensor_msgs.msg", CameraInfo=Mock(), Image=Mock(), Imu=Mock())
    module("std_msgs.msg", String=SimpleNamespace, UInt8MultiArray=Mock())
    module("std_srvs.srv", Trigger=Mock())
    module("rclpy.duration", Duration=Mock())
    module(
        "rclpy.qos",
        DurabilityPolicy=Mock(),
        QoSProfile=Mock(),
        ReliabilityPolicy=Mock(),
    )
    module(
        "rclpy.time",
        Time=SimpleNamespace(from_msg=lambda stamp: SimpleNamespace(nanoseconds=stamp)),
    )
    module(
        "tf2_ros",
        Buffer=Mock(),
        ExtrapolationException=FutureExtrapolationError,
        StaticTransformBroadcaster=Mock(),
        TransformException=RuntimeError,
        TransformListener=Mock(),
    )
    module("catbot_interfaces.msg", BodyKinematicState=Mock())
    spec = importlib.util.spec_from_file_location(
        "catbot_sim.physical",
        PROJECT_ROOT_DIR / "src/catbot_sim/catbot_sim/physical.py",
    )
    physical = importlib.util.module_from_spec(spec)
    monkeypatch.setitem(sys.modules, "catbot_sim.physical", physical)
    spec.loader.exec_module(physical)
    result = physical.PhysicalInputs.__new__(physical.PhysicalInputs)
    result.node = Mock(lock=threading.Lock())
    result.node.get_clock.return_value.now.return_value.nanoseconds = 100_000_000_000
    result.ground_lock = threading.RLock()
    result.ground_generation = 0
    result.last_ground_stamp = 0
    result.last_ground_attempt = result.last_ground_report = float("-inf")
    result.ground_future = None
    result.ground_executor = Mock()
    result.ground_estimator = Mock()
    result.ground_executor.submit.side_effect = lambda *args: Future()
    result.ground_tracker = GroundTracker()
    result.ground_filter = result.ground_tracker.filter
    result.command_override = Mock()
    result.ground_status = Mock()
    result.ground_pose = Mock()
    result.ground_depth_timeout = 0.75
    result.skew = 0.1
    result.estimate_ground = result.ground_ready = True
    for now in (0, 0.5, 1, 1.5, 2):
        result.ground_tracker.observe(
            0.4, {"inlier_fraction": 0.95, "rms_m": 0.002}, now
        )
    result.ground_tracker.events.clear()
    result.height = 0.4
    result.samples = {
        "depth": (
            SimpleNamespace(header=SimpleNamespace(stamp=100_000_000_000)),
            100.0,
        ),
        "intrinsics": (Mock(), 100.0),
        "odom": (Mock(), 100.0),
    }
    return result


def complete(inputs, height=0.6, *, generation=0, observed=99.9):
    inputs.ground_future = Future()
    inputs.ground_future.set_result(
        (
            height,
            {"inlier_fraction": 0.95, "rms_m": 0.002},
            [0, 0, 0],
            "map",
            100_000_000_000,
        )
    )
    inputs.future_generation, inputs.future_observed = generation, observed


def test_reset_preserves_feedback_floor_and_ignores_pre_reset_result(inputs):
    complete(inputs)
    response = inputs.reset_ground(None, SimpleNamespace())
    assert response.success
    assert inputs.ground_ready
    assert inputs.height == pytest.approx(0.4, rel=0, abs=0)
    inputs.command_override.assert_called_with(True)
    inputs.update_ground(inputs.samples, 100)
    assert inputs.height == pytest.approx(0.4, rel=0, abs=0)
    assert inputs.ground_filter.height == pytest.approx(0.4, rel=0, abs=0)
    assert not inputs.ground_filter.candidates
    inputs.ground_executor.submit.assert_not_called()
    report = json.loads(inputs.ground_status.publish.call_args.args[0].data)
    assert report["state"] == "resetting"
    assert report["using_previous_correction"]


def test_slow_depth_worker_does_not_block_control_thread(inputs):
    inputs.update_ground(inputs.samples, 100)
    assert inputs.ground_future is not None
    assert not inputs.ground_future.done()
    for _ in range(10):
        inputs.update_ground(inputs.samples, 100.01)
    inputs.ground_executor.submit.assert_called_once()
    assert inputs.height == pytest.approx(0.4)
    assert inputs.ground_ready
    inputs.command_override.assert_called_with(False)


def test_distinct_depth_is_required_after_background_result(inputs):
    complete(inputs, height=0.4)
    inputs.last_ground_stamp = 100_000_000_000
    inputs.update_ground(inputs.samples, 100)
    inputs.update_ground(inputs.samples, 100.1)
    inputs.ground_executor.submit.assert_not_called()
    assert inputs.height == pytest.approx(0.4)
    assert inputs.ground_ready


def failed(inputs, error, *, generation=0, observed=99.9):
    inputs.ground_future = Future()
    inputs.ground_future.set_exception(error)
    inputs.future_generation, inputs.future_observed = generation, observed


def test_future_extrapolation_skips_frame_without_unavailable(inputs):
    failed(
        inputs,
        FutureExtrapolationError(
            "Lookup would require extrapolation into the future. "
            "Requested time 100 but the latest data is at time 99"
        ),
    )
    inputs.update_ground(inputs.samples, 100)
    assert inputs.height == pytest.approx(0.4, rel=0, abs=0)
    assert inputs.ground_ready
    assert inputs.ground_filter.height == pytest.approx(0.4, rel=0, abs=0)
    assert inputs.ground_tracker.failure_started is None
    assert len(inputs.ground_tracker.error) == 0
    inputs.node.get_logger.return_value.warning.assert_not_called()
    inputs.command_override.assert_called_with(False)
    report = json.loads(inputs.ground_status.publish.call_args.args[0].data)
    assert report["state"] == "active"
    assert not report["operator_cmd_overridden"]


def test_past_extrapolation_still_reports_unavailable(inputs):
    failed(
        inputs,
        FutureExtrapolationError(
            "Lookup would require extrapolation into the past. "
            "Requested time 90 but the earliest data is at time 99"
        ),
    )
    inputs.update_ground(inputs.samples, 100)
    assert inputs.ground_tracker.failure_started is not None
    inputs.node.get_logger.return_value.warning.assert_called_once()
    assert inputs.height == pytest.approx(0.4, rel=0, abs=0)
    assert inputs.ground_ready


def test_fit_waits_half_a_second_for_capture_time_tf(inputs, monkeypatch):
    physical = sys.modules["catbot_sim.physical"]
    monkeypatch.setattr(physical, "ground_reference", lambda *args, **kwargs: (0.4, {}))
    rotation = SimpleNamespace(w=1.0, x=0.0, y=0.0, z=0.0)
    translation = SimpleNamespace(x=0.0, y=0.0, z=0.0)
    transform = SimpleNamespace(rotation=rotation, translation=translation)
    inputs.tf_buffer = Mock()
    inputs.tf_buffer.lookup_transform.return_value = SimpleNamespace(
        transform=transform
    )
    inputs.world_frame = "map"
    inputs.camera_rotation = [1.0, 0.0, 0.0, 0.0]
    inputs.camera_offset = [0.0, 0.0, 0.0]
    samples = {
        "odom": (
            SimpleNamespace(
                header=SimpleNamespace(frame_id="map"), child_frame_id="body"
            ),
            0,
        ),
        "depth": (
            SimpleNamespace(
                header=SimpleNamespace(
                    stamp=123, frame_id="zed_left_camera_frame_optical"
                )
            ),
            0,
        ),
        "intrinsics": (Mock(), 0),
    }
    height, *_ = inputs.fit_ground_sample(samples)
    assert height == pytest.approx(0.4, rel=0, abs=0)
    duration = sys.modules["rclpy.duration"].Duration
    assert duration.call_args.kwargs["seconds"] == pytest.approx(0.5, rel=0, abs=0)
    assert inputs.tf_buffer.lookup_transform.call_count == 2
    for call in inputs.tf_buffer.lookup_transform.call_args_list:
        assert call.kwargs["timeout"] is duration.return_value


def test_expired_results_and_missing_depth_keep_feedback_floor(inputs):
    complete(inputs, observed=98)
    inputs.update_ground({}, 100)
    inputs.update_ground({}, 105)
    report = json.loads(inputs.ground_status.publish.call_args.args[0].data)
    assert report["state"] == "error"
    assert report["operator_cmd_overridden"]
    assert inputs.height == pytest.approx(0.4, rel=0, abs=0)
    assert inputs.ground_ready
    inputs.node.get_logger.return_value.warning.assert_called_once()
    inputs.node.get_logger.return_value.error.assert_called_once()
    inputs.close()
    inputs.ground_executor.shutdown.assert_called_once_with(
        wait=True, cancel_futures=True
    )


def test_floor_tracking_runs_without_a_worker_snapshot(inputs, monkeypatch):
    module = sys.modules[type(inputs).__module__]
    monkeypatch.setattr(module.time, "monotonic", lambda: 100.0)
    inputs.track_ground()
    inputs.ground_executor.submit.assert_called_once()
    inputs.ground_status.publish.assert_called_once()
    report = json.loads(inputs.ground_status.publish.call_args.args[0].data)
    assert report["state"] != "starting"
