# /// script
# requires-python = ">=3.10,<3.11"
# dependencies = ["torch==2.14.0", "rsl-rl-lib==5.4.2", "wandb==0.30.0"]
#
# [tool.uv.sources]
# torch = [{ index = "pytorch-cpu", marker = "sys_platform == 'linux'" }]
# torchvision = [{ index = "pytorch-cpu", marker = "sys_platform == 'linux'" }]
#
# [[tool.uv.index]]
# name = "pytorch-cpu"
# url = "https://download.pytorch.org/whl/cpu"
# explicit = true
# ///
"""Download and prepare a selected W&B checkpoint for the ROS policy node.

Run `uv run pull_policy.py RUN_ID [CHECKPOINT_NUMBER]` from this directory.
The default project is hiromon-rochester-institute-of-technology/catbot;
omitting the checkpoint selects the latest checkpoint in the specified
run. This prepares a policy without starting ROS or moving hardware;
the Orin policy launches
(`physical_orin` / `simulation_orin`, or `catbot_supervisor_orin orin.launch.py`)
then use the successfully prepared bundle by default. Policy runs on the
Orin only; there is no Pi-side pull.
"""

import importlib
import os
import sys
from pathlib import Path

# Bare-script invocation (uv run, no ROS/PYTHONPATH): mirror run_worker.py so
# catbot_policy and its catbot_description sibling resolve from the source tree.
POLICY_ROOT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(POLICY_ROOT_DIR))
description_root = os.environ.get(
    "CATBOT_DESCRIPTION_PACKAGE_ROOT",
    str(POLICY_ROOT_DIR.parent / "catbot_description"),
)
sys.path.insert(0, description_root)
sys.path.insert(0, str(POLICY_ROOT_DIR.parent / "catbot_supervisor_orin"))
main = importlib.import_module("catbot_policy.deployment").main

if __name__ == "__main__":
    main()
