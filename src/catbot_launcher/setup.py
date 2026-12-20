from pathlib import Path

from setuptools import find_packages, setup

package_name = "catbot_launcher"

setup(
    name=package_name,
    version="0.0.1",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (
            str(Path("share") / package_name / "launch"),
            sorted(str(p) for p in Path("launch").glob("*.launch.py")),
        ),
        (
            str(Path("share") / package_name / "config"),
            sorted(str(p) for p in Path("config").glob("*.yaml"))
            + sorted(str(p) for p in Path("config").glob("*.json")),
        ),
    ],
    install_requires=["setuptools", "PyYAML"],
    entry_points={
        "console_scripts": [
            "zed_watchdog = catbot_launcher.zed_watchdog:main",
            "diagnostics = catbot_launcher.diagnostics:main",
        ]
    },
    zip_safe=True,
    maintainer="ROS User",
    maintainer_email="user@example.com",
    description="ROS 2 launch files for CatBot services.",
    license="Apache-2.0",
)
