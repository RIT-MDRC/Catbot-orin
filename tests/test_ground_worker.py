"""Real isolated Open3D fitting, invalid-scene recovery and child cleanup."""

import multiprocessing

import numpy as np
import pytest
from catbot_sim.ground_worker import GroundEstimator


def floor():
    x, y = np.meshgrid(np.linspace(-0.3, 0.3, 20), np.linspace(-0.3, 0.3, 20))
    return np.column_stack((x.ravel(), y.ravel(), np.full(x.size, -0.4)))


@pytest.mark.parametrize("fault", ["invalid-scene", "child-exit"])
def test_estimator_recovers_after_failure_and_close_releases_children(fault):
    previous_children = set(multiprocessing.active_children())
    estimator = GroundEstimator()
    try:
        normal, offset, quality = estimator.fit(floor(), [0.0, 0.0, 1.0])
        assert offset == pytest.approx(0.4)
        assert normal == pytest.approx([0, 0, 1])
        assert quality["confidence"] == pytest.approx(1)
        if fault == "invalid-scene":
            with pytest.raises(ValueError, match="insufficient"):
                estimator.fit(np.empty((0, 3)), [0.0, 0.0, 1.0])
        else:
            # Inject an OS process failure, without depending on estimator fields.
            for child in set(multiprocessing.active_children()) - previous_children:
                child.kill()
                child.join(timeout=2)
            with pytest.raises(RuntimeError, match="unavailable"):
                estimator.fit(floor(), [0.0, 0.0, 1.0])
        assert estimator.fit(floor(), [0.0, 0.0, 1.0])[1] == pytest.approx(0.4)
    finally:
        estimator.close()
    assert not (set(multiprocessing.active_children()) - previous_children)
    with pytest.raises(RuntimeError, match="closed"):
        estimator.fit(floor(), [0.0, 0.0, 1.0])
