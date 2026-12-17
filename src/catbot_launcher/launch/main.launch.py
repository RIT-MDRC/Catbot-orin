from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    camera_model = LaunchConfiguration("camera_model")
    camera_name = LaunchConfiguration("camera_name")
    serial_number = LaunchConfiguration("serial_number")
    config_file = LaunchConfiguration("config_file")

    zed_launch_file = PythonLaunchDescriptionSource(
        [
            FindPackageShare("zed_wrapper"),
            "/launch/zed_camera.launch.py",
        ]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("enable_camera", default_value="true"),
            DeclareLaunchArgument("publish_imu_tf", default_value="true"),
            DeclareLaunchArgument("enable_diagnostics", default_value="true"),
            DeclareLaunchArgument(
                "monitor_camera", default_value=LaunchConfiguration("enable_camera")
            ),
            DeclareLaunchArgument("monitor_robot", default_value="false"),
            DeclareLaunchArgument("monitor_motors", default_value="true"),
            DeclareLaunchArgument("monitor_odometry", default_value="false"),
            DeclareLaunchArgument("diagnostics_startup_timeout", default_value="60.0"),
            DeclareLaunchArgument("diagnostics_stream_timeout", default_value="2.0"),
            DeclareLaunchArgument("diagnostics_frame_timeout", default_value="10.0"),
            DeclareLaunchArgument("enable_foxglove", default_value="true"),
            DeclareLaunchArgument("foxglove_address", default_value="127.0.0.1"),
            DeclareLaunchArgument("foxglove_port", default_value="8765"),
            DeclareLaunchArgument(
                "camera_model",
                default_value="zed2i",
                description="ZED camera model (for example: zedx, zed2i, or zedm)",
            ),
            DeclareLaunchArgument(
                "camera_name",
                default_value="zed",
                description="ROS namespace used for the camera topics",
            ),
            DeclareLaunchArgument(
                "imu_topic", default_value=["/", camera_name, "/zed_node/imu/data"]
            ),
            DeclareLaunchArgument(
                "odom_topic", default_value=["/", camera_name, "/zed_node/odom"]
            ),
            DeclareLaunchArgument(
                "serial_number",
                default_value="0",
                description=(
                    "Camera serial number; 0 selects the first available camera"
                ),
            ),
            DeclareLaunchArgument(
                "config_file",
                default_value=PathJoinSubstitution(
                    [
                        FindPackageShare("catbot_launcher"),
                        "config",
                        "zed_params.yaml",
                    ]
                ),
                description="ROS parameter overrides for the ZED wrapper",
            ),
            IncludeLaunchDescription(
                zed_launch_file,
                condition=IfCondition(LaunchConfiguration("enable_camera")),
                launch_arguments={
                    "camera_model": camera_model,
                    "camera_name": camera_name,
                    "serial_number": serial_number,
                    "node_log_type": "screen",
                    "enable_ipc": "false",
                    "ros_params_override_path": config_file,
                    "publish_imu_tf": LaunchConfiguration("publish_imu_tf"),
                }.items(),
            ),
            Node(
                package="catbot_launcher",
                executable="diagnostics",
                name="catbot_diagnostics",
                condition=IfCondition(LaunchConfiguration("enable_diagnostics")),
                output="screen",
                parameters=[
                    {
                        **{
                            key: ParameterValue(
                                LaunchConfiguration(key), value_type=bool
                            )
                            for key in (
                                "monitor_camera",
                                "monitor_robot",
                                "monitor_motors",
                                "monitor_odometry",
                            )
                        },
                        "camera_name": camera_name,
                        "imu_topic": LaunchConfiguration("imu_topic"),
                        "odom_topic": LaunchConfiguration("odom_topic"),
                        **{
                            key: ParameterValue(
                                LaunchConfiguration("diagnostics_" + key),
                                value_type=float,
                            )
                            for key in (
                                "startup_timeout",
                                "stream_timeout",
                                "frame_timeout",
                            )
                        },
                    }
                ],
            ),
            Node(
                package="foxglove_bridge",
                condition=IfCondition(LaunchConfiguration("enable_foxglove")),
                executable="foxglove_bridge",
                name="foxglove_bridge",
                output="screen",
                parameters=[
                    {
                        "address": LaunchConfiguration("foxglove_address"),
                        "port": ParameterValue(
                            LaunchConfiguration("foxglove_port"), value_type=int
                        ),
                    }
                ],
            ),
        ]
    )
