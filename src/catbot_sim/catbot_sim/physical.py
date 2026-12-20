"""Fresh camera/encoder snapshots in the policy's model coordinate system."""

import json
import math
import threading
import time
from collections import deque
from collections.abc import Callable, Sequence
from concurrent.futures import Future, ThreadPoolExecutor
from typing import TYPE_CHECKING, NamedTuple, Protocol, TypeVar, cast

from catbot_policy.mapping import actuator_to_joint_radians
from geometry_msgs.msg import PoseStamped, TransformStamped, Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, Imu
from std_msgs.msg import String, UInt8MultiArray
from std_srvs.srv import Trigger
from tf2_ros import (
    Buffer,
    ExtrapolationException,
    StaticTransformBroadcaster,
    TransformException,
    TransformListener,
)

from catbot_interfaces.msg import BodyKinematicState
from catbot_sim.ground import (
    GROUND_FILTER_DEFAULTS,
    GroundPose,
    GroundTracker,
    ground_reference,
)
from catbot_sim.ground_worker import GroundEstimator
from catbot_sim.sensor_timing import align_samples

if TYPE_CHECKING:
    from builtin_interfaces.msg import Time as TimeMsg
    from geometry_msgs.msg import Point, Quaternion, Vector3
    from rclpy.callback_groups import CallbackGroup
    from rclpy.clock import Clock
    from rclpy.node import (
        Logger,
        Node,
        Publisher,
        Service,
        ServiceType,
        Subscription,
        Timer,
    )
    from rclpy.parameter import Parameter

    from catbot_interfaces.msg import ActuatorKinematicState
    from catbot_sim.config import MappingData, ParameterReader

QUATERNION_COMPONENTS = 4
MIN_QUATERNION_NORM = 1e-6
COORDINATE_COUNT = 3
GROUND_REPORT_INTERVAL_SECONDS = 0.2
GROUND_ATTEMPT_INTERVAL_SECONDS = 0.5
FOOT_COUNT = 4


def multiply(a: Sequence[float], b: Sequence[float]) -> list[float]:
    w, x, y, z = a
    v, i, j, k = b
    return [
        w * v - x * i - y * j - z * k,
        w * i + x * v + y * k - z * j,
        w * j - x * k + y * v + z * i,
        w * k + x * j - y * i + z * v,
    ]


def inverse(q: Sequence[float]) -> list[float]:
    return [q[0], -q[1], -q[2], -q[3]]


def rotate(q: Sequence[float], vector: Sequence[float]) -> list[float]:
    return multiply(multiply(q, [0.0, *vector]), inverse(q))[1:]


def normalized(values: Sequence[float]) -> list[float]:
    if len(values) != QUATERNION_COMPONENTS or not all(
        math.isfinite(v) for v in values
    ):
        raise ValueError("Expected finite quaternion w,x,y,z")
    norm = math.sqrt(sum(v * v for v in values))
    if norm < MIN_QUATERNION_NORM:
        raise ValueError("Zero orientation quaternion")
    return [v / norm for v in values]


def xyz(value: "Vector3 | Point") -> list[float]:
    return [value.x, value.y, value.z]


GroundSampleResult = tuple[float, dict[str, float | int], list[float], str, "TimeMsg"]

if TYPE_CHECKING:
    SampleMessage = (
        Imu | Odometry | BodyKinematicState | Image | CameraInfo | UInt8MultiArray
    )
    Samples = dict[str, tuple[SampleMessage, float]]


_MsgT = TypeVar("_MsgT")
_ReqT = TypeVar("_ReqT")
_RespT = TypeVar("_RespT")
_ValueT = TypeVar("_ValueT")


class PhysicalNode(Protocol):
    """Bridge node surface physical inputs rely on."""

    lock: threading.Lock

    def create_publisher(
        self, msg_type: type[_MsgT], topic: str, qos: QoSProfile | int
    ) -> "Publisher[_MsgT]": ...
    def create_subscription(
        self,
        msg_type: type[_MsgT],
        topic: str,
        callback: Callable[[_MsgT], None],
        qos: QoSProfile | int,
    ) -> "Subscription[_MsgT]": ...
    def create_service(
        self,
        srv_type: "ServiceType[_ReqT, _RespT]",
        service_name: str,
        callback: Callable[[_ReqT, _RespT], _RespT],
        *,
        callback_group: "CallbackGroup | None" = ...,
    ) -> "Service[_ReqT, _RespT]": ...
    def create_timer(
        self, timer_period_sec: float, callback: Callable[[], None]
    ) -> "Timer": ...
    def declare_parameter(self, name: str, value: _ValueT) -> "Parameter[_ValueT]": ...
    def get_clock(self) -> "Clock": ...
    def get_logger(self) -> "Logger": ...


class _SnapshotInputs(NamedTuple):
    imu: Imu
    odom: Odometry
    joints: BodyKinematicState
    by_name: "dict[str, ActuatorKinematicState]"
    times: list[float]
    camera_times: list[float]
    ros_now: float
    joint_synchronized: bool


class _BodyKinematics(NamedTuple):
    position: list[float]
    angular: list[float]
    qpos: list[float]
    qvel: list[float]


class PhysicalInputs:
    def _validate_sensor_settings(self) -> None:
        if (
            not all(
                math.isfinite(v)
                for v in [
                    self.timeout,
                    self.skew,
                    self.ground_depth_timeout,
                    self.height,
                    self.camera_ground_height,
                    self.threshold,
                    *self.camera_offset,
                ]
            )
            or self.timeout <= 0
            or self.ground_depth_timeout <= 0
            or self.skew < 0
            or self.camera_ground_height < 0
            or (self.camera_ground_height > 0 and not self.camera_height_frame)
            or (self.estimate_ground and self.camera_ground_height > 0)
            or len(self.camera_offset) != COORDINATE_COUNT
        ):
            raise ValueError("Invalid physical sensor settings")

    def _init_ground_interfaces(
        self, node: PhysicalNode, param: "ParameterReader"
    ) -> None:
        if self.estimate_ground:
            self.ground_estimator = GroundEstimator()
            self.ground_executor = ThreadPoolExecutor(
                max_workers=1, thread_name_prefix="ground-depth"
            )
            self.ground_status = node.create_publisher(
                String,
                "/camera/ground/status",
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            )
            self.ground_pose = node.create_publisher(
                PoseStamped, "/camera/ground/reference", 1
            )
            node.create_service(Trigger, "/camera/ground/reset", self.reset_ground)
            node.create_timer(0.1, self.track_ground)
            for key, message, topic, qos in (
                (
                    "depth",
                    Image,
                    param("depth_topic", "/zed/zed_node/depth/depth_registered"),
                    QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
                ),
                (
                    "intrinsics",
                    CameraInfo,
                    param("camera_info_topic", "/zed/zed_node/depth/camera_info"),
                    QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
                ),
            ):
                node.create_subscription(
                    message,
                    str(topic),
                    lambda msg, name=key: self.receive(name, msg),
                    qos,
                )

    def __init__(
        self,
        node: PhysicalNode,
        mapping: "MappingData",
        sensors: dict[str, object] | None = None,
        command_override: Callable[[bool], None] | None = None,
    ) -> None:
        self.node, self.mapping = node, mapping
        self.samples: Samples = {}
        self.sample_history: dict[str, deque[tuple[SampleMessage, float]]] = {
            name: deque(maxlen=128) for name in ("imu", "joints")
        }
        self.world_tf = StaticTransformBroadcaster(cast("Node", node))
        self.odom_frame: str | None = None
        self.last_snapshot: float | None = None
        self.published_ground_height: float | None = None
        self.last_ground_attempt = float("-inf")
        self.ground_lock = threading.RLock()
        self.command_override = command_override or (lambda enabled: None)
        self.ground_future: Future[GroundSampleResult] | None = None
        self.ground_generation = 0
        self.last_ground_stamp = 0
        self.last_ground_report = float("-inf")
        self.blocked_reason: str | None = "Waiting for IMU, odometry and joint states"
        self.ground_detail = "Waiting for depth ground reference"

        def param(name: str, default: object) -> object:
            if sensors is not None and name in sensors:
                return sensors[name]
            return node.declare_parameter(name, default).value

        read_param = cast("ParameterReader", param)

        self.timeout = float(read_param("sensor_timeout", 0.25))
        self.skew = float(read_param("sensor_max_skew", 0.25))
        # Depth processing is slower than control telemetry. Only floor fitting
        # uses this bound; IMU/odometry/encoder freshness stays unchanged.
        self.ground_depth_timeout = float(read_param("ground_depth_timeout", 0.75))
        self.height = float(read_param("ground_height_offset", 0.35))
        self.estimate_ground = bool(read_param("estimate_ground_from_depth", False))
        self.ground_ready = not self.estimate_ground
        self.ground_tracker = GroundTracker(
            window=int(
                read_param(
                    "ground_filter_window",
                    GROUND_FILTER_DEFAULTS["ground_filter_window"],
                )
            ),
            alpha=float(
                read_param(
                    "ground_filter_alpha", GROUND_FILTER_DEFAULTS["ground_filter_alpha"]
                )
            ),
            grace_seconds=float(
                read_param(
                    "ground_obstruction_grace_seconds",
                    GROUND_FILTER_DEFAULTS["ground_obstruction_grace_seconds"],
                )
            ),
            max_jump=float(
                read_param("ground_max_jump", GROUND_FILTER_DEFAULTS["ground_max_jump"])
            ),
            reacquire_samples=int(
                read_param(
                    "ground_reacquire_samples",
                    GROUND_FILTER_DEFAULTS["ground_reacquire_samples"],
                )
            ),
            reacquire_seconds=float(
                read_param(
                    "ground_reacquire_seconds",
                    GROUND_FILTER_DEFAULTS["ground_reacquire_seconds"],
                )
            ),
            reacquire_tolerance_m=float(
                read_param(
                    "ground_reacquire_tolerance_m",
                    GROUND_FILTER_DEFAULTS["ground_reacquire_tolerance_m"],
                )
            ),
            reacquire_max_gap_seconds=float(
                read_param(
                    "ground_reacquire_max_gap_seconds",
                    GROUND_FILTER_DEFAULTS["ground_reacquire_max_gap_seconds"],
                )
            ),
            repeat_window_seconds=float(
                read_param(
                    "ground_repeat_window_seconds",
                    GROUND_FILTER_DEFAULTS["ground_repeat_window_seconds"],
                )
            ),
            repeat_verification_seconds=float(
                read_param(
                    "ground_repeat_verification_seconds",
                    GROUND_FILTER_DEFAULTS["ground_repeat_verification_seconds"],
                )
            ),
            max_drift_rate_m_s=float(
                read_param(
                    "ground_max_drift_rate_m_s",
                    GROUND_FILTER_DEFAULTS["ground_max_drift_rate_m_s"],
                )
            ),
        )
        self.ground_filter = self.ground_tracker.filter
        self.camera_ground_height = float(read_param("camera_ground_height", 0.0))
        self.camera_height_frame = str(read_param("camera_height_frame", ""))
        self.threshold = float(read_param("contact_height", 0.02))
        self.estimate_contacts = bool(read_param("estimate_contacts", True))
        self.camera_rotation = normalized(
            list(read_param("body_from_camera_wxyz", [1.0, 0.0, 0.0, 0.0]))
        )
        self.imu_rotation = normalized(
            list(read_param("body_from_imu_wxyz", [1.0, 0.0, 0.0, 0.0]))
        )
        self.world_frame = str(read_param("world_frame", ""))
        self.imu_mount_from_tf = bool(read_param("imu_mount_from_tf", False))
        if (
            self.imu_mount_from_tf
            or self.world_frame
            or self.camera_ground_height > 0
            or self.estimate_ground
        ):
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, cast("Node", node))
        self.camera_offset = [
            float(v) for v in read_param("body_to_camera_xyz", [0.0, 0.0, 0.0])
        ]
        self.remove_gravity = bool(read_param("imu_includes_gravity", True))
        self._validate_sensor_settings()
        self.acceleration = node.create_publisher(
            Vector3Stamped, "/body/state/linear_acceleration", 1
        )
        self._init_ground_interfaces(node, read_param)
        for key, message, topic in (
            ("imu", Imu, read_param("imu_topic", "/zed/zed_node/imu/data")),
            ("odom", Odometry, read_param("odom_topic", "/zed/zed_node/odom")),
            ("joints", BodyKinematicState, "/body/state/position"),
        ):
            node.create_subscription(
                message,
                topic,
                lambda msg, name=key: self.receive(name, msg),
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
            )
        node.create_subscription(
            UInt8MultiArray,
            str(read_param("contact_topic", "/body/state/foot_contacts")),
            lambda msg: self.receive("contacts", msg),
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        node.get_logger().warning(
            "Physical feedback requires calibrated camera/IMU mounting. "
            + (
                "Ground height is estimated from depth. "
                if self.estimate_ground
                else "Ground height uses the configured startup reference. "
            )
            + (
                "Foot contact is estimated from flat-ground kinematics when no "
                "contact sample is available."
                if self.estimate_contacts
                else "A fresh four-foot contact topic is required."
            )
        )

    def track_ground(self) -> None:
        """Keep floor acquisition independent of worker/profile readiness."""
        with self.node.lock:
            samples = dict(self.samples)
        self.update_ground(samples, time.monotonic())

    def receive(self, name: str, message: "SampleMessage") -> None:
        with self.node.lock:
            sample = (message, time.monotonic())
            self.samples[name] = sample
            if name in self.sample_history:
                self.sample_history[name].append(sample)

    def reset_ground(
        self, request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        with self.ground_lock:
            self.ground_generation += 1
            self.ground_tracker.reset()
            # A reset must see new depth, not reuse a previously captured frame.
            self.last_ground_stamp = max(
                self.last_ground_stamp, self.node.get_clock().now().nanoseconds
            )
            self.publish_ground_status(time.monotonic(), force=True)
        response.success = True
        response.message = (
            "Ground tracker reset accepted; verifying fresh depth while "
            "retaining previous correction"
        )
        return response

    def close(self) -> None:
        if self.estimate_ground:
            self.ground_executor.shutdown(wait=True, cancel_futures=True)
            self.ground_estimator.close()

    def fit_ground_sample(self, samples: "Samples") -> GroundSampleResult:
        """Expensive depth/TF work is isolated from fresh control feedback."""
        odom = cast("Odometry", samples["odom"][0])
        image = cast("Image", samples["depth"][0])
        info = cast("CameraInfo", samples["intrinsics"][0])
        captured = Time.from_msg(image.header.stamp)
        frame = self.world_frame or odom.header.frame_id
        # Depth can arrive before its matching TF: at the ZED's 5 Hz publish
        # rate one frame is 0.2 s, and the observed TF lag reached 0.3 s, so a
        # 0.1 s wait could never close the gap. This runs in the dedicated
        # ground thread, so a bounded 0.5 s wait leaves control and TF
        # callbacks free to run. Keep the original capture timestamp; the
        # completed result still has to pass the depth freshness checks.
        timeout = Duration(seconds=min(0.5, self.ground_depth_timeout))
        transform = self.tf_buffer.lookup_transform(
            frame, image.header.frame_id, captured, timeout=timeout
        ).transform
        camera = self.tf_buffer.lookup_transform(
            frame, odom.child_frame_id, captured, timeout=timeout
        ).transform
        q = camera.rotation
        body_q = multiply(
            normalized([q.w, q.x, q.y, q.z]), inverse(self.camera_rotation)
        )
        body_position = [
            p - o
            for p, o in zip(
                xyz(camera.translation), rotate(body_q, self.camera_offset), strict=True
            )
        ]
        q = transform.rotation
        # The configured world/map is gravity aligned. Instantaneous specific
        # force is not gravity during walking, so never fix the normal to it.
        height, quality = ground_reference(
            image,
            info,
            GroundPose([q.w, q.x, q.y, q.z], xyz(transform.translation), body_position),
            gravity_up=[0.0, 0.0, 1.0],
            fit=self.ground_estimator.fit,
        )
        return height, quality, body_position, frame, image.header.stamp

    def publish_ground_status(self, now: float, *, force: bool = False) -> None:
        report = self.ground_tracker.status(now)
        self.ground_detail = report["detail"]
        self.command_override(report["operator_cmd_overridden"])
        logger = self.node.get_logger()
        for level, message in self.ground_tracker.events:
            # Humble associates severity with the call site, so keep separate
            # static calls for each transition severity.
            if level == "warning":
                logger.warning(message)
            elif level == "error":
                logger.error(message)
            else:
                logger.info(message)
        self.ground_tracker.events.clear()
        if force or now - self.last_ground_report >= GROUND_REPORT_INTERVAL_SECONDS:
            self.ground_status.publish(String(data=json.dumps(report, allow_nan=False)))
            self.last_ground_report = now

    def _apply_ground_result(
        self,
        future: Future[GroundSampleResult],
        now: float,
        observed: float,
    ) -> None:
        result = future.result()
        if now - observed > self.ground_depth_timeout:
            raise ValueError("Floor depth calculation expired; waiting for fresh depth")
        height, quality, position, frame, stamp = result
        result_age = (
            self.node.get_clock().now().nanoseconds - Time.from_msg(stamp).nanoseconds
        ) * 1e-9
        if not -self.skew <= result_age <= self.ground_depth_timeout:
            raise ValueError("Calculated floor depth is stale or out of sync")
        self.ground_tracker.observe(height, quality, observed)
        if self.ground_filter.height is not None:
            self.height = self.ground_filter.height
            self.ground_ready = True
            reference = PoseStamped()
            reference.header.frame_id, reference.header.stamp = (
                frame,
                stamp,
            )
            reference.pose.position.x, reference.pose.position.y = position[:2]
            reference.pose.position.z = -self.height
            reference.pose.orientation.w = 1.0
            self.ground_pose.publish(reference)

    def _submit_ground_sample(self, samples: "Samples", now: float) -> None:
        if (
            "depth" not in samples
            or "intrinsics" not in samples
            or "odom" not in samples
        ):
            raise ValueError("Waiting for depth, camera intrinsics and odometry")
        image = cast("Image", samples["depth"][0])
        received = samples["depth"][1]
        captured = Time.from_msg(image.header.stamp).nanoseconds
        age = (self.node.get_clock().now().nanoseconds - captured) * 1e-9
        if (
            captured <= 0
            or not 0 <= now - received <= self.ground_depth_timeout
            or not -self.skew <= age <= self.ground_depth_timeout
        ):
            raise ValueError("Depth image is stale or its clock is out of sync")
        if (
            self.ground_future is None
            and captured > self.last_ground_stamp
            and now - self.last_ground_attempt >= GROUND_ATTEMPT_INTERVAL_SECONDS
        ):
            self.last_ground_attempt = now
            self.last_ground_stamp = captured
            self.future_generation = self.ground_generation
            self.future_observed = received
            self.ground_future = self.ground_executor.submit(
                self.fit_ground_sample, samples
            )

    def _collect_ground_future(self, now: float) -> None:
        if self.ground_future is not None and self.ground_future.done():
            future, generation, observed = (
                self.ground_future,
                self.future_generation,
                self.future_observed,
            )
            self.ground_future = None
            if generation == self.ground_generation:
                try:
                    self._apply_ground_result(future, now, observed)
                except ExtrapolationException as error:
                    # The matching TF had still not arrived after the
                    # bounded wait. Skip this depth frame only: the next
                    # frame is attempted once TF catches up, so do not
                    # wipe verification progress or start an obstruction
                    # episode the way a real floor loss does. Any other
                    # extrapolation (e.g. into the past) still reports.
                    if "extrapolation into the future" not in str(error):
                        self.ground_tracker.unavailable(str(error), now)
                except (
                    TransformException,
                    ValueError,
                    KeyError,
                    TypeError,
                    RuntimeError,
                    ImportError,
                ) as error:
                    self.ground_tracker.unavailable(str(error), now)

    def update_ground(self, samples: "Samples", now: float) -> None:
        """Always observe; fitting/reacquisition never depend on Policy worker state."""
        with self.ground_lock:
            self._collect_ground_future(now)
            if (
                self.ground_future is not None
                and now - self.future_observed > self.ground_depth_timeout
            ):
                self.ground_tracker.unavailable(
                    "Waiting for a fresh completed floor calculation", now
                )
            try:
                self._submit_ground_sample(samples, now)
            except (ValueError, KeyError, TypeError) as error:
                self.ground_tracker.unavailable(str(error), now)
            self.publish_ground_status(now)

    def blocked(self, reason: str) -> None:
        self.blocked_reason = reason

    def _validate_inputs(self, samples: "Samples", now: float) -> _SnapshotInputs | str:
        unavailable = [
            k
            for k in ("imu", "odom", "joints")
            if k not in samples or not 0 <= now - samples[k][1] <= self.timeout
        ]
        if unavailable:
            return "Missing or stale inputs: " + ", ".join(unavailable)
        imu = cast("Imu", samples["imu"][0])
        odom = cast("Odometry", samples["odom"][0])
        joints = cast("BodyKinematicState", samples["joints"][0])
        stamps = [imu.header.stamp, odom.header.stamp, joints.stamp]
        times = [s.sec + s.nanosec * 1e-9 for s in stamps]
        ros_now = self.node.get_clock().now().nanoseconds * 1e-9
        camera_times = times[:2]
        if (
            any(
                t <= 0 or not -self.skew <= ros_now - t <= self.timeout
                for t in camera_times
            )
            or max(camera_times) - min(camera_times) > self.skew
        ):
            return "IMU or odometry timestamps are stale or disagree"
        joint_time = times[2]
        joint_synchronized = (
            joint_time > 0
            and -self.skew <= ros_now - joint_time <= self.timeout
            and max(times) - min(times) <= self.skew
        )
        if (
            imu.angular_velocity_covariance[0] < 0
            or odom.pose.covariance[0] < 0
            or odom.twist.covariance[0] < 0
        ):
            return "IMU or odometry covariance marks the measurement invalid"
        by_name = {a.actuator_name: a for a in joints.actuators}
        if len(by_name) != len(joints.actuators) or any(
            n not in by_name or not by_name[n].valid
            for n in self.mapping["actuator_names"]
        ):
            return "Joint state roster is incomplete, duplicated or invalid"
        if not odom.header.frame_id or (
            self.odom_frame and odom.header.frame_id != self.odom_frame
        ):
            return "Odometry frame is missing or changed"
        return _SnapshotInputs(
            imu, odom, joints, by_name, times, camera_times, ros_now, joint_synchronized
        )

    def _camera_pose_checked(
        self, odom: Odometry, orientation: "Quaternion"
    ) -> tuple[list[float], list[float]]:
        camera_q = normalized(
            [orientation.w, orientation.x, orientation.y, orientation.z]
        )
        camera_position = xyz(odom.pose.pose.position)
        if self.world_frame and self.world_frame != odom.header.frame_id:
            # ZED's odometry starts at the camera's pose, including its tilt.
            # Convert to the gravity-aligned map before deriving body pose.
            world_from_odom = self.tf_buffer.lookup_transform(
                self.world_frame,
                odom.header.frame_id,
                Time.from_msg(odom.header.stamp),
            ).transform
            q = world_from_odom.rotation
            rotation = normalized([q.w, q.x, q.y, q.z])
            camera_q = multiply(rotation, camera_q)
            camera_position = [
                a + b
                for a, b in zip(
                    rotate(rotation, camera_position),
                    xyz(world_from_odom.translation),
                    strict=True,
                )
            ]
        return camera_q, camera_position

    def _camera_pose(self, odom: Odometry) -> str | tuple[list[float], list[float]]:
        orientation = odom.pose.pose.orientation
        try:
            return self._camera_pose_checked(odom, orientation)
        except (TransformException, ValueError):
            return "Waiting for world-to-odometry TF"

    def _anchor_camera_height(
        self,
        odom: Odometry,
        camera_q: Sequence[float],
        camera_position: Sequence[float],
    ) -> str | None:
        if (
            self.odom_frame is None
            and not self.estimate_ground
            and self.camera_ground_height > 0
        ):
            try:
                # The lens midpoint differs from the mounting link used by
                # odometry. Transform that measured point before anchoring.
                camera_to_measured = self.tf_buffer.lookup_transform(
                    odom.child_frame_id,
                    self.camera_height_frame,
                    Time.from_msg(odom.header.stamp),
                ).transform.translation
            except TransformException:
                return "Waiting for measured camera mounting TF"
            measured_offset = rotate(camera_q, xyz(camera_to_measured))
            measured_world_z = camera_position[2] + measured_offset[2]
            if not math.isfinite(measured_world_z):
                return "Measured camera height is not finite"
            self.height = self.camera_ground_height - measured_world_z
            self.node.get_logger().info(
                f"Anchored ground from {self.camera_height_frame}: "
                f"camera height {self.camera_ground_height:.3f} m, "
                f"world height offset {self.height:.3f} m"
            )
        return None

    def _resolve_imu_rotation(self, odom: Odometry, imu: Imu) -> list[float] | str:
        imu_rotation = self.imu_rotation
        if self.imu_mount_from_tf:
            if not odom.child_frame_id or not imu.header.frame_id:
                return "Camera or IMU frame is missing"
            try:
                camera_from_imu = self.tf_buffer.lookup_transform(
                    odom.child_frame_id, imu.header.frame_id, Time()
                ).transform.rotation
                imu_rotation = multiply(
                    self.camera_rotation,
                    normalized(
                        [
                            camera_from_imu.w,
                            camera_from_imu.x,
                            camera_from_imu.y,
                            camera_from_imu.z,
                        ]
                    ),
                )
            except (TransformException, ValueError):
                return "Waiting for camera-to-IMU mounting TF"
        return imu_rotation

    def _body_kinematics(
        self,
        inputs: _SnapshotInputs,
        body_q: Sequence[float],
        camera_position: Sequence[float],
        imu_rotation: Sequence[float],
    ) -> _BodyKinematics | str:
        offset_world = rotate(body_q, self.camera_offset)
        position = [p - o for p, o in zip(camera_position, offset_world, strict=True)]
        position[2] += self.height
        angular = rotate(imu_rotation, xyz(inputs.imu.angular_velocity))
        camera_velocity_body = rotate(
            self.camera_rotation, xyz(inputs.odom.twist.twist.linear)
        )
        x, y, z = angular
        a, b, c = self.camera_offset
        cross = [y * c - z * b, z * a - x * c, x * b - y * a]
        velocity_world = rotate(
            body_q, [v - o for v, o in zip(camera_velocity_body, cross, strict=True)]
        )
        positions, velocities = [], []
        for i, name in enumerate(self.mapping["actuator_names"]):
            state = inputs.by_name[name]
            sign = self.mapping["signs"][i]
            positions.append(
                actuator_to_joint_radians(
                    state.position_degrees, sign, self.mapping["offsets_degrees"][i]
                )
            )
            velocities.append(
                actuator_to_joint_radians(state.velocity_degrees_per_second, sign)
            )
        qpos, qvel = (
            [*position, *body_q, *positions],
            [*velocity_world, *angular, *velocities],
        )
        if not all(math.isfinite(v) for v in [*qpos, *qvel]):
            return "Body pose or velocity is not finite"
        return _BodyKinematics(position, angular, qpos, qvel)

    def _resolve_contacts(
        self, samples: "Samples", now: float
    ) -> list[bool] | str | None:
        contacts = None
        if "contacts" in samples and now - samples["contacts"][1] <= self.timeout:
            values = list(cast("UInt8MultiArray", samples["contacts"][0]).data)
            if len(values) != FOOT_COUNT or any(v not in (0, 1) for v in values):
                return "Foot contacts must contain four binary values"
            contacts = [bool(v) for v in values]
        elif not self.estimate_contacts:
            return "Waiting for fresh foot contacts"
        return contacts

    def _publish_ground_transform(self, odom: Odometry) -> None:
        if self.published_ground_height != self.height:
            transform = TransformStamped()
            transform.header.stamp = odom.header.stamp
            transform.header.frame_id = self.world_frame or odom.header.frame_id
            transform.child_frame_id = "robot/world"
            transform.transform.translation.z = -self.height
            transform.transform.rotation.w = 1.0
            self.world_tf.sendTransform(transform)
            self.published_ground_height = self.height

    def _publish_acceleration(
        self,
        odom: Odometry,
        imu: Imu,
        imu_rotation: Sequence[float],
        body_q: Sequence[float],
    ) -> None:
        self.odom_frame = odom.header.frame_id
        if imu.linear_acceleration_covariance[0] >= 0:
            accel = rotate(imu_rotation, xyz(imu.linear_acceleration))
            if self.remove_gravity:
                gravity = rotate(inverse(body_q), [0.0, 0.0, -9.81])
                accel = [a + g for a, g in zip(accel, gravity, strict=True)]
            if all(math.isfinite(v) for v in accel):
                msg = Vector3Stamped()
                msg.header.stamp = imu.header.stamp
                msg.header.frame_id = "robot/body_1_quadruped"
                msg.vector.x, msg.vector.y, msg.vector.z = accel
                self.acceleration.publish(msg)

    def _resolve_pose(
        self, odom: Odometry, imu: Imu
    ) -> tuple[list[float], list[float], list[float]] | str:
        pose = self._camera_pose(odom)
        if isinstance(pose, str):
            return pose
        camera_q, camera_position = pose
        reason = self._anchor_camera_height(odom, camera_q, camera_position)
        if reason:
            return reason
        imu_rotation = self._resolve_imu_rotation(odom, imu)
        if isinstance(imu_rotation, str):
            return imu_rotation
        return camera_q, camera_position, imu_rotation

    def snapshot(self, command: list[float]) -> dict[str, object] | None:
        with self.node.lock:
            samples = dict(self.samples)
            history = {
                name: tuple(values) for name, values in self.sample_history.items()
            }
        now = time.monotonic()
        samples = align_samples(samples, history, now, self.timeout)
        if self.estimate_ground:
            self.update_ground(samples, now)
        inputs = self._validate_inputs(samples, now)
        if isinstance(inputs, str):
            return self.blocked(inputs)
        imu, odom = inputs.imu, inputs.odom
        times, camera_times = inputs.times, inputs.camera_times
        ros_now, joint_synchronized = inputs.ros_now, inputs.joint_synchronized
        pose = self._resolve_pose(odom, imu)
        if isinstance(pose, str):
            return self.blocked(pose)
        camera_q, camera_position, imu_rotation = pose
        body_q = multiply(camera_q, inverse(self.camera_rotation))
        kinematics = self._body_kinematics(
            inputs, body_q, camera_position, imu_rotation
        )
        if isinstance(kinematics, str):
            return self.blocked(kinematics)
        qpos, qvel = kinematics.qpos, kinematics.qvel
        contacts = self._resolve_contacts(samples, now)
        if isinstance(contacts, str):
            return self.blocked(contacts)
        self._publish_ground_transform(odom)
        self._publish_acceleration(odom, imu, imu_rotation, body_q)
        elapsed = (
            min(now - self.last_snapshot, self.timeout) if self.last_snapshot else 0.001
        )
        self.last_snapshot = now
        preview_only = not joint_synchronized or (
            self.estimate_ground and not self.ground_ready
        )
        if not joint_synchronized:
            self.blocked_reason = (
                "Joint timestamp is stale or out of sync; check Pi/Orin clocks"
            )
        elif preview_only:
            self.blocked_reason = self.ground_detail
        else:
            self.blocked_reason = None
        # Receipt time is local and remains meaningful when the Pi clock is not.
        # Never use this snapshot for policy feedback while clocks disagree.
        age_times = camera_times if not joint_synchronized else times
        return {
            "preview_only": preview_only,
            "sample_time": min(
                now - max(ros_now - t for t in age_times),
                *(samples[k][1] for k in ("imu", "odom", "joints")),
            ),
            "version": 1,
            "qpos": qpos,
            "qvel": qvel,
            "command": command,
            "elapsed": max(elapsed, 1e-6),
            "contacts": contacts,
            "contact_height": self.threshold,
        }
