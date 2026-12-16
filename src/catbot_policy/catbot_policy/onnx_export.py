"""Standalone ONNX export of a scripted policy actor.

deployment.export_checkpoint runs this module in a clean interpreter:
the ONNX exporter stack (protobuf registration, dynamo caches, module
state left by test doubles) is sensitive to host-process state, and a
bundle export must not depend on what the calling process did earlier.
"""

import sys
from pathlib import Path

import torch


def main(argv=None) -> None:
    arguments = argv or sys.argv[1:]
    scripted, output = (Path(argument) for argument in arguments[:2])
    dimension = int(arguments[2]) if len(arguments) > 2 else 90
    module = torch.jit.load(str(scripted), map_location="cpu").eval()
    torch.onnx.export(
        module,
        torch.zeros(1, dimension),
        str(output),
        input_names=["observation"],
        output_names=["action"],
        opset_version=17,
        dynamo=False,
    )


if __name__ == "__main__":
    main()
