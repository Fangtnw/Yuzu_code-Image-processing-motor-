"""Isolated, guarded Motor 7 commissioning; other slaves remain passive."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command


def generate_launch_description() -> LaunchDescription:
    share = Path(get_package_share_directory("motor_controller"))
    description = {
        "robot_description": ParameterValue(
            Command(["xacro ", str(share / "urdf" / "motor7_commissioning.urdf.xacro")]),
            value_type=str,
        )
    }
    control = Node(
        package="controller_manager", executable="ros2_control_node",
        parameters=[description, str(share / "config" / "motor7_commissioning_controllers.yaml")],
        output="screen",
    )
    return LaunchDescription([
        control,
        Node(package="controller_manager", executable="spawner",
             arguments=["joint_state_broadcaster", "-c", "/controller_manager"], output="screen"),
        Node(package="controller_manager", executable="spawner",
             arguments=["motor7_raw_position_controller", "-c", "/controller_manager"], output="screen"),
        Node(package="motor_controller", executable="motor7_commissioning_guard", output="screen"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[description], output="screen"),
        RegisterEventHandler(OnProcessExit(target_action=control,
            on_exit=[EmitEvent(event=Shutdown(reason="ros2_control_node exited"))])),
    ])
