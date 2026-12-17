"""Keep ROS collection explicit; selecting ROS requires working bindings."""


def pytest_ignore_collect(collection_path: object, config: object) -> bool | None:
    if collection_path.name.startswith(
        "test_ros_"
    ) and "ros" not in config.option.markexpr.replace("not ros", ""):
        return True
    # Let pytest's built-in directory exclusions handle virtual environments.
    return None
