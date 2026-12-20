"""Type declarations for ``rclpy.node``, typed to this repository's use.

Only the Node surface this repository's nodes call. Publishers,
subscriptions, services, and clients stay generic over their
message/service types so call sites keep checking.
"""

from collections.abc import Callable
from typing import Final, Generic, Protocol, TypeVar

from rclpy.callback_groups import CallbackGroup
from rclpy.clock import Clock
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile
from rclpy.task import Future

_MsgT = TypeVar("_MsgT")
_ReqT = TypeVar("_ReqT")
_RespT = TypeVar("_RespT")
_ValueT = TypeVar("_ValueT")
_MsgT_co = TypeVar("_MsgT_co", covariant=True)
_ReqT_co = TypeVar("_ReqT_co", covariant=True)
_RespT_co = TypeVar("_RespT_co", covariant=True)

class ServiceType(Protocol[_ReqT_co, _RespT_co]):
    """Generated ROS service class carrying nested Request/Response."""

    Request: Final[type[_ReqT_co]]
    Response: Final[type[_RespT_co]]

class Publisher(Generic[_MsgT]):
    def publish(self, msg: _MsgT) -> None: ...
    def get_subscription_count(self) -> int: ...

class Subscription(Generic[_MsgT_co]): ...
class Service(Generic[_ReqT, _RespT]): ...

class Client(Generic[_ReqT, _RespT]):
    def call_async(self, request: _ReqT) -> Future[_RespT]: ...
    def service_is_ready(self) -> bool: ...
    def wait_for_service(self, timeout_sec: float = ...) -> bool: ...

class Timer:
    def cancel(self) -> None: ...
    def reset(self) -> None: ...

class Logger:
    def info(self, message: str) -> None: ...
    def warning(self, message: str) -> None: ...
    def error(self, message: str) -> None: ...
    def fatal(self, message: str) -> None: ...
    def debug(self, message: str) -> None: ...

class Node:
    def __init__(self, node_name: str) -> None: ...
    def create_publisher(
        self, msg_type: type[_MsgT], topic: str, qos: QoSProfile | int
    ) -> Publisher[_MsgT]: ...
    def create_subscription(
        self,
        msg_type: type[_MsgT],
        topic: str,
        callback: Callable[[_MsgT], None],
        qos: QoSProfile | int,
    ) -> Subscription[_MsgT]: ...
    def create_service(
        self,
        srv_type: ServiceType[_ReqT, _RespT],
        service_name: str,
        callback: Callable[[_ReqT, _RespT], _RespT],
        *,
        callback_group: CallbackGroup | None = ...,
    ) -> Service[_ReqT, _RespT]: ...
    def create_client(
        self, srv_type: ServiceType[_ReqT, _RespT], service_name: str
    ) -> Client[_ReqT, _RespT]: ...
    def create_timer(
        self,
        timer_period_sec: float,
        callback: Callable[[], None],
        clock: Clock | None = ...,
    ) -> Timer: ...
    def declare_parameter(self, name: str, value: _ValueT) -> Parameter[_ValueT]: ...
    def get_clock(self) -> Clock: ...
    def get_logger(self) -> Logger: ...
    def destroy_node(self) -> bool: ...
    def destroy_subscription(self, subscription: Subscription[_MsgT]) -> bool: ...
