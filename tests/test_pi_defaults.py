"""Pin vendored Pi defaults against the test-only Catbot checkout.

catbot_supervisor_orin.pi_defaults vendors RPI_DEFAULTS and
FOUNDATION_DEFAULTS because the Pi packages are not in the Orin
workspace. CI checks Catbot out at external/Catbot (test-only,
never a submodule) so this test can compare against the owners:
catbot_supervisor_pi.rpi_configuration and
foundation.configuration. Edit the Pi repo first, then update
pi_defaults.py in the same pin-bump PR.
"""

from pathlib import Path

import pytest
from catbot_supervisor_orin.pi_defaults import FOUNDATION_DEFAULTS, RPI_DEFAULTS

CHECKOUT = Path(__file__).parents[1] / "external/Catbot"


@pytest.mark.skipif(
    not (CHECKOUT / "src/catbot_supervisor_pi").is_dir(),
    reason="test-only Catbot checkout absent or pre-Phase-3 layout",
)
def test_pi_defaults_match_pi_repo_owners():
    from catbot_supervisor_pi.rpi_configuration import (
        RPI_DEFAULTS as OWNER_RPI_DEFAULTS,
    )
    from foundation.configuration import (
        FOUNDATION_DEFAULTS as OWNER_FOUNDATION_DEFAULTS,
    )

    assert RPI_DEFAULTS == OWNER_RPI_DEFAULTS
    assert FOUNDATION_DEFAULTS == OWNER_FOUNDATION_DEFAULTS
