"""Launch the integrated seven-motor Yuzu peeler control system and GUI."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command, LaunchConfiguration


def generate_launch_description() -> LaunchDescription:
    gui_only = LaunchConfiguration("gui_only")
    backend_enabled = UnlessCondition(gui_only)
    package_share = Path(get_package_share_directory("motor_controller"))
    robot_description = {
        "robot_description": ParameterValue(
            Command(
                ["xacro ", str(package_share / "urdf" / "azd3a_motor1_motor2.urdf.xacro")]
            ),
            value_type=str,
        )
    }
    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        condition=backend_enabled,
        parameters=[
            robot_description,
            str(package_share / "config" / "azd3a_motor1_motor2_controllers.yaml"),
        ],
        output="screen",
    )
    nodes = [
        control_node,
        Node(
            package="controller_manager",
            executable="spawner",
            condition=backend_enabled,
            arguments=["joint_state_broadcaster", "-c", "/controller_manager"],
            output="screen",
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            condition=backend_enabled,
            arguments=["motor1_raw_position_controller", "-c", "/controller_manager"],
            output="screen",
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            condition=backend_enabled,
            arguments=["motor2_raw_velocity_controller", "-c", "/controller_manager"],
            output="screen",
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            condition=backend_enabled,
            arguments=["motor4_raw_position_controller", "-c", "/controller_manager"],
            output="screen",
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            condition=backend_enabled,
            arguments=["motor7_raw_position_controller", "-c", "/controller_manager"],
            output="screen",
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            condition=backend_enabled,
            arguments=["motor3_raw_position_controller", "-c", "/controller_manager"],
            output="screen",
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            condition=backend_enabled,
            arguments=["motor6_raw_position_controller", "-c", "/controller_manager"],
            output="screen",
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            condition=backend_enabled,
            arguments=["motor5_raw_position_controller", "-c", "/controller_manager"],
            output="screen",
        ),
        Node(
            package="motor_controller",
            executable="azd3a_motor1_position_guard",
            condition=backend_enabled,
            parameters=[{
                "feedback_joint_name": "motor1_motor2",
                "min_position_m": 0.0,
                "max_position_m": 0.250,
                "max_velocity_m_s": 0.450,
                "max_acceleration_m_s2": 0.225,
            }],
            output="screen",
        ),
        Node(
            package="motor_controller",
            executable="azd3a_motor2_velocity_guard",
            condition=backend_enabled,
            parameters=[{
                "max_rpm": 416.0,
                "max_acceleration_rpm_s": 832.0,
                "command_timeout_s": 0.5,
            }],
            output="screen",
        ),
        Node(
            package="motor_controller",
            executable="azd3a_motor4_position_guard",
            condition=backend_enabled,
            output="screen",
        ),
        Node(
            package="motor_controller",
            executable="motor7_position_guard",
            condition=backend_enabled,
            output="screen",
        ),
        Node(
            package="motor_controller",
            executable="azd3a_motor3_position_guard",
            condition=backend_enabled,
            output="screen",
        ),
        Node(
            package="motor_controller",
            executable="azd3a_motor6_conveyor_guard",
            condition=backend_enabled,
            parameters=[{
                "max_rpm": 60.0,
                "max_acceleration_rpm_s": 120.0,
                "command_timeout_s": 0.5,
                "feedback_joint": "motor1_motor2",
                "velocity_interface": "motor6_velocity",
            }],
            output="screen",
        ),
        Node(
            package="motor_controller",
            executable="azd3a_motor5_position_guard",
            condition=backend_enabled,
            output="screen",
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            condition=backend_enabled,
            parameters=[robot_description],
            output="screen",
        ),
        Node(package="motor_controller", executable="yuzu_peeler_gui", output="screen"),
        RegisterEventHandler(
            OnProcessExit(
                target_action=control_node,
                on_exit=[EmitEvent(event=Shutdown(reason="ros2_control_node exited"))],
            ),
            condition=backend_enabled,
        ),
    ]
    return LaunchDescription([
        DeclareLaunchArgument(
            "gui_only", default_value="false",
            description="Open only the operator GUI; do not start EtherCAT controllers or motor guards",
        ),
        *nodes,
    ])
