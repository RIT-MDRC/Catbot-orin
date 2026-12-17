from pathlib import Path

from setuptools import find_packages, setup

setup(
    name="catbot_supervisor_orin",
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/catbot_supervisor_orin"],
        ),
        ("share/catbot_supervisor_orin", ["package.xml"]),
        (
            str(Path("share") / "catbot_supervisor_orin" / "launch"),
            sorted(str(p) for p in Path("launch").glob("*.py")),
        ),
    ],
    python_requires=">=3.10",
    install_requires=[],
    zip_safe=False,
    maintainer="Catbot",
    maintainer_email="hiroto125takeuchi@gmail.com",
    description=(
        "Orin supervisor node: policy lifecycle, preflight, telemetry, offline jobs"
    ),
    license="MIT",
    entry_points={
        "console_scripts": [
            "orin = catbot_supervisor_orin.orin:main",
        ]
    },
)
