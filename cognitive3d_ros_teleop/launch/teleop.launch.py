"""Launch cognitive3d_ros_teleop's node.

`params_file` is required: start from this package's config/teleop.yaml. The room token is read
from C3D_TELEOP_TOKEN or C3D_TELEOP_TOKEN_FILE in the environment this launch runs in, never from
the params file.

The node is online, and can be given commands, for as long as it runs. Stopping it is the kill
switch: it publishes zero on its way out and holds no control afterwards.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "params_file",
            description="The teleop parameters; copy config/teleop.yaml from this package."),
        Node(
            package="cognitive3d_ros_teleop",
            executable="teleop_node",
            name="cognitive3d_teleop",
            output="screen",
            parameters=[LaunchConfiguration("params_file")],
        ),
    ])
