"""Isolate native plane fitting from ROS callbacks and the feedback loop."""

import importlib
import multiprocessing
import os
import threading
from collections.abc import Callable
from multiprocessing.connection import Connection


def _load_floor_plane(connection: Connection) -> Callable[..., object] | None:
    try:
        return importlib.import_module("catbot_sim.ground_fit").floor_plane
    except (ImportError, OSError, RuntimeError) as error:
        connection.send(("startup_error", str(error)))
        return None


def _serve_requests(connection: Connection, floor_plane: Callable[..., object]) -> None:
    while True:
        request = connection.recv()
        if request is None:
            return
        try:
            connection.send((True, floor_plane(*request)))
        except (ValueError, RuntimeError) as error:
            connection.send((False, str(error)))


def _serve(connection: Connection) -> None:
    try:
        os.environ.setdefault("OMP_NUM_THREADS", "1")
        floor_plane = _load_floor_plane(connection)
        if floor_plane is None:
            return
        connection.send("ready")
        _serve_requests(connection, floor_plane)
    except (EOFError, OSError):
        return
    finally:
        connection.close()


class GroundEstimator:
    """One persistent fit process, one outstanding request, bounded waits."""

    def __init__(self, timeout: float = 2.0, startup_timeout: float = 15.0) -> None:
        self.timeout, self.startup_timeout = timeout, startup_timeout
        self.process = self.connection = None
        self.closed = False
        self.lock = threading.Lock()

    def _stop(self) -> None:
        if self.connection is not None:
            self.connection.close()
            self.connection = None
        if self.process is not None:
            self.process.terminate()
            self.process.join(timeout=1)
            if self.process.is_alive():
                self.process.kill()
                self.process.join(timeout=1)
            self.process.close()
            self.process = None

    def _exchange(self, points: list, up: list) -> tuple:
        if self.process is None:
            context = multiprocessing.get_context("spawn")
            self.connection, child = context.Pipe()
            self.process = context.Process(target=_serve, args=(child,), daemon=True)
            self.process.start()
            child.close()
            if not self.connection.poll(self.startup_timeout):
                raise TimeoutError("Ground estimator startup timed out")
            ready = self.connection.recv()
            if ready != "ready":
                raise OSError("Ground estimator startup failed: " + str(ready))
        self.connection.send((points, up))
        if not self.connection.poll(self.timeout):
            raise TimeoutError("Ground plane fit timed out")
        return self.connection.recv()

    def fit(self, points: list, up: list) -> tuple:
        with self.lock:
            if self.closed:
                raise RuntimeError("Ground estimator closed")
            try:
                success, value = self._exchange(points, up)
            except (EOFError, OSError, TimeoutError) as error:
                self._stop()
                raise RuntimeError(
                    "Ground estimator unavailable: " + str(error)
                ) from error
            if not success:
                raise ValueError(value)
            return value

    def close(self) -> None:
        with self.lock:
            self.closed = True
            self._stop()
