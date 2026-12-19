"""Source/installed entry point for the isolated inference environment."""

import importlib
import os
import sys
from pathlib import Path

# The uv project is data inside the shared policy package, not a ROS installation.
policy_root = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(policy_root))
# Launchers resolve the installed description package before clearing ROS paths.
# A direct source invocation can also find its sibling stdlib package.
description_root = os.environ.get(
    "CATBOT_DESCRIPTION_PACKAGE_ROOT", str(policy_root.parent / "catbot_description")
)
sys.path.insert(0, description_root)
main = importlib.import_module("catbot_policy.worker").main

if __name__ == "__main__":
    main()
