"""Start the RoboStack-RT differential drive and optional visualization."""

from pathlib import Path

from launch import LaunchContext, LaunchDescription, LaunchDescriptionEntity
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.events.process import ProcessExited
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackagePrefix, FindPackageShare
import xacro


def _start_nodes(context: LaunchContext) -> list[LaunchDescriptionEntity]:
    share = Path(FindPackageShare("robostack_bringup").perform(context))
    can_interface = LaunchConfiguration("can_interface").perform(context)
    controllers = str(share / "config" / "controllers.yaml")
    urdf_path = share / "description" / "robostack_diffbot.urdf.xacro"
    description = xacro.process_file(
        str(urdf_path), mappings={"can_interface": can_interface}
    )
    simulator = ExecuteProcess(
        cmd=[
            PathJoinSubstitution([
                FindPackagePrefix("robostack_motor_sim"),
                "lib",
                "robostack_motor_sim",
                "robostack_motor_sim",
            ]),
            "--interface", can_interface, "--rate", "500",
        ],
        condition=IfCondition(LaunchConfiguration("launch_sim")),
        output="screen",
    )
    state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{
            "robot_description": ParameterValue(
                description.toxml(), value_type=str
            ),
        }],
        output="screen",
    )
    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[controllers],
        remappings=[("robot_description", "/robot_description")],
        output="screen",
    )

    def spawner(name: str) -> Node:
        return Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                name,
                "--controller-manager", "/controller_manager",
                "--controller-manager-timeout", "20",
                "--param-file", controllers,
            ],
            output="screen",
        )

    def after_broadcaster(
        event: ProcessExited, launch_context: LaunchContext
    ) -> list[LaunchDescriptionEntity]:
        if launch_context.is_shutdown:
            return []
        if event.returncode == 0:
            return [spawner("diff_drive_controller")]
        return [EmitEvent(event=Shutdown(
            reason="joint_state_broadcaster failed to start"
        ))]

    broadcaster = spawner("joint_state_broadcaster")
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", str(share / "rviz" / "robostack.rviz")],
        condition=IfCondition(LaunchConfiguration("use_rviz")),
        output="screen",
    )
    return [
        simulator,
        state_publisher,
        controller_manager,
        RegisterEventHandler(OnProcessExit(
            target_action=broadcaster, on_exit=after_broadcaster
        )),
        broadcaster,
        rviz,
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("can_interface", default_value="vcan0"),
        DeclareLaunchArgument("launch_sim", default_value="true"),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        OpaqueFunction(function=_start_nodes),
    ])
