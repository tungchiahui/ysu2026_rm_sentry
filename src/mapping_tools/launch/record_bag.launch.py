"""Optional ROS launch entry for the same recorder used by map.sh."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    root = Path(__file__).resolve().parents[1]
    return LaunchDescription([
        DeclareLaunchArgument("name", default_value="", description="Run name under mapping_tools/data"),
        DeclareLaunchArgument("config", default_value=str(root / "config" / "mapping.yaml")),
        ExecuteProcess(
            cmd=[str(root / "map.sh"), "record", LaunchConfiguration("name"),
                 "--config", LaunchConfiguration("config")],
            output="screen",
            sigterm_timeout="60",
            sigkill_timeout="15",
        ),
    ])
