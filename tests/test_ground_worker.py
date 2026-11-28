"""Real isolated Open3D fitting, invalid-scene recovery and child cleanup."""

import numpy as np
import pytest
from catbot_sim.ground_worker import GroundEstimator


def floor():
    x, y = np.meshgrid(np.linspace(-0.3, 0.3, 20), np.linspace(-0.3, 0.3, 20))
    return np.column_stack((x.ravel(), y.ravel(), np.full(x.size, -0.4)))


def test_native_estimator_is_isolated_reusable_and_recovers_from_child_exit():
    estimator = GroundEstimator()
    try:
        normal, offset, quality = estimator.fit(floor(), [0.0, 0.0, 1.0])
        assert offset == pytest.approx(0.4)
        assert normal == pytest.approx([0, 0, 1])
        assert quality["confidence"] == pytest.approx(1)
        original = estimator.process.pid
        with pytest.raises(ValueError, match="insufficient"):
            estimator.fit(np.empty((0, 3)), [0.0, 0.0, 1.0])
        assert estimator.process.pid == original
        assert estimator.fit(floor(), [0.0, 0.0, 1.0])[1] == pytest.approx(0.4)
        estimator.process.kill()
        estimator.process.join(timeout=2)
        with pytest.raises(RuntimeError, match="unavailable"):
            estimator.fit(floor(), [0.0, 0.0, 1.0])
        assert estimator.fit(floor(), [0.0, 0.0, 1.0])[1] == pytest.approx(0.4)
        assert estimator.process.pid != original
    finally:
        estimator.close()
    assert estimator.process is None
    with pytest.raises(RuntimeError, match="closed"):
        estimator.fit(floor(), [0.0, 0.0, 1.0])
