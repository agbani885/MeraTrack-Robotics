"""Start the tracker against an already running simulation."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _launch_tracker(context):
    # Empty optional arguments preserve the values in config_file.
    overrides = {}
    for name, value_type in (
        ("use_sim_time", bool), ("use_stamped_cmd_vel", bool),
        ("output_dir", str), ("output_csv", str),
        ("trajectory", str), ("duration_s", float),
    ):
        value = LaunchConfiguration(name).perform(context)
        if value:
            # Humble coerces a substitution result, but type-checks literal
            # strings immediately. Keep the substitution until evaluation.
            overrides[name] = ParameterValue(LaunchConfiguration(name), value_type=value_type)
    return [Node(
        package="mera_burger",
        executable="mera_tracker",
        name="mera_tracker",
        output="screen",
        parameters=[
            LaunchConfiguration("config_file").perform(context), overrides,
        ],
    )]


def generate_launch_description():
    config_default = PathJoinSubstitution(
        [FindPackageShare("mera_burger"), "config", "tracking.yaml"]
    )
    arguments = [
        DeclareLaunchArgument("config_file", default_value=config_default),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("use_stamped_cmd_vel", default_value=""),
        DeclareLaunchArgument("output_dir", default_value=""),
        DeclareLaunchArgument("output_csv", default_value=""),
        DeclareLaunchArgument("trajectory", default_value=""),
        DeclareLaunchArgument("duration_s", default_value=""),
    ]
    return LaunchDescription(arguments + [OpaqueFunction(function=_launch_tracker)])
