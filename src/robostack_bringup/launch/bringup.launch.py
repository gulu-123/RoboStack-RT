"""Start the differential drive with optional Linux real-time tuning."""

import os
from pathlib import Path
import signal
import tempfile
import time

from launch import LaunchContext, LaunchDescription, LaunchDescriptionEntity
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnProcessStart, OnShutdown
from launch.events import Shutdown, matches_action
from launch.events.process import ProcessExited, ProcessStarted, SignalProcess
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackagePrefix, FindPackageShare
import xacro


_RT_HINT = (
    "Check /etc/security/limits.d/99-robostack-rt.conf, run "
    "sudo ./scripts/setup_rt_limits.sh if needed, and log in again."
)


def _rt_int(context: LaunchContext, name: str) -> int:
    try:
        return int(LaunchConfiguration(name).perform(context))
    except ValueError as exc:
        raise RuntimeError(f"{name} must be an integer") from exc


def _manager_is_realtime(pid: int, priority: int, core: int) -> bool:
    process = Path("/proc") / str(pid)
    try:
        status = (process / "status").read_text().splitlines()
        locked = next(
            (int(line.split()[1]) for line in status
             if line.startswith("VmLck:")), 0
        )
        tids = list((process / "task").iterdir())
    except FileNotFoundError:
        return False
    if locked == 0:
        return False

    for task in tids:
        tid = int(task.name)
        try:
            if (os.sched_getscheduler(tid) == os.SCHED_FIFO
                    and os.sched_getparam(tid).sched_priority == priority
                    and os.sched_getaffinity(tid) == {core}):
                return True
        except ProcessLookupError:
            continue
    return False


def _start_nodes(context: LaunchContext) -> list[LaunchDescriptionEntity]:
    share = Path(FindPackageShare("robostack_bringup").perform(context))
    can_interface = LaunchConfiguration("can_interface").perform(context)
    controllers = str(share / "config" / "controllers.yaml")
    urdf_path = share / "description" / "robostack_diffbot.urdf.xacro"
    description = xacro.process_file(
        str(urdf_path), mappings={"can_interface": can_interface}
    )
    rt_enabled = IfCondition(
        LaunchConfiguration("enable_rt")
    ).evaluate(context)
    sim_condition = IfCondition(LaunchConfiguration("launch_sim"))
    launch_sim = sim_condition.evaluate(context)
    controller_parameters: list[str | dict[str, bool | int | list[int]]] = [
        controllers
    ]
    simulator_args = ["--interface", can_interface, "--rate", "500"]
    priority = 0
    cm_core = -1
    if rt_enabled:
        priority = _rt_int(context, "rt_priority")
        cm_core = _rt_int(context, "cm_cpu_core")
        allowed = os.sched_getaffinity(0)
        if not 1 <= priority <= 99:
            raise RuntimeError("rt_priority must be in [1, 99]")
        if cm_core not in allowed:
            raise RuntimeError(f"cm_cpu_core {cm_core} is unavailable")
        if launch_sim:
            sim_core = _rt_int(context, "sim_cpu_core")
            if sim_core not in allowed or sim_core == cm_core:
                raise RuntimeError(
                    "sim_cpu_core must be available and differ from "
                    "cm_cpu_core"
                )
            simulator_args += [
                "--mlock", "--rt-prio", str(priority), "--cpu-core",
                str(sim_core),
            ]
        controller_parameters.append({
            "lock_memory": True,
            "thread_priority": priority,
            "cpu_affinity": [cm_core],
        })

    def guard_env(name: str) -> dict[str, str]:
        library = os.getenv("ROBOSTACK_GUARD_LIBRARY")
        if not library:
            return {}
        return {
            "LD_PRELOAD": library + " " + os.getenv("LD_PRELOAD", ""),
            "ROBOSTACK_RT_GUARD_REPORT_PATH": os.environ[f"ROBOSTACK_{name}_GUARD_PATH"],
        }

    simulator = ExecuteProcess(
        additional_env=guard_env("SIM"),
        cmd=[
            PathJoinSubstitution([
                FindPackagePrefix("robostack_motor_sim"),
                "lib",
                "robostack_motor_sim",
                "robostack_motor_sim",
            ]),
            *simulator_args,
        ],
        condition=sim_condition,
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
    manager_env = guard_env("HW")
    manual_probe = (os.getenv("ROBOSTACK_HW_RUSAGE_PATH")
                    and not os.getenv("ROBOSTACK_HW_FINISH_FLAG"))
    if manual_probe:
        # Keep terminal SIGINT from ending the FIFO loop before its final snapshot.
        marker = tempfile.NamedTemporaryFile()
        marker.write(bytes(1))
        marker.flush()
        manager_env["ROBOSTACK_HW_FINISH_FLAG"] = marker.name

    controller_manager = Node(
        prefix=["setsid"] if manual_probe else None,
        additional_env=manager_env,
        package="controller_manager",
        executable="ros2_control_node",
        parameters=controller_parameters,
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

    def check_manager(
        launch_context: LaunchContext, pid: int, deadline: float
    ) -> list[LaunchDescriptionEntity]:
        if launch_context.is_shutdown:
            return []
        if _manager_is_realtime(pid, priority, cm_core):
            return [broadcaster]
        if time.monotonic() >= deadline:
            raise RuntimeError(
                f"controller_manager did not attain memory locking, "
                f"SCHED_FIFO({priority}) and CPU {cm_core}. {_RT_HINT}"
            )
        return [TimerAction(period=0.1, actions=[OpaqueFunction(
            function=check_manager, args=[pid, deadline]
        )])]

    def after_manager_start(
        event: ProcessStarted, launch_context: LaunchContext
    ) -> list[LaunchDescriptionEntity]:
        return check_manager(
            launch_context, event.pid, time.monotonic() + 5.0
        )

    def after_simulator_exit(
        event: ProcessExited, launch_context: LaunchContext
    ) -> list[LaunchDescriptionEntity]:
        if not launch_context.is_shutdown:
            raise RuntimeError(
                f"Realtime simulator exited with code {event.returncode}. "
                f"{_RT_HINT}"
            )
        return []

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", str(share / "rviz" / "robostack.rviz")],
        condition=IfCondition(LaunchConfiguration("use_rviz")),
        output="screen",
    )
    actions: list[LaunchDescriptionEntity] = [
        RegisterEventHandler(OnProcessExit(
            target_action=broadcaster, on_exit=after_broadcaster
        )),
    ]
    if rt_enabled:
        actions.append(RegisterEventHandler(OnProcessStart(
            target_action=controller_manager, on_start=after_manager_start
        )))
        if launch_sim:
            actions.append(RegisterEventHandler(OnProcessExit(
                target_action=simulator, on_exit=after_simulator_exit
            )))
    actions.extend([simulator, state_publisher, controller_manager])
    if manual_probe:
        def finish_probe(event: Shutdown, ctx: LaunchContext) -> list[LaunchDescriptionEntity]:
            marker.seek(0)
            marker.write(bytes([1]))
            marker.flush()
            time.sleep(0.05)
            marker.close()
            if event.due_to_sigint and not ctx.noninteractive:
                return [EmitEvent(event=SignalProcess(
                    process_matcher=matches_action(controller_manager),
                    signal_number=signal.SIGINT,
                ))]
            return []

        actions.append(RegisterEventHandler(OnShutdown(on_shutdown=finish_probe)))
    if not rt_enabled:
        actions.append(broadcaster)
    actions.append(rviz)
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("can_interface", default_value="vcan0"),
        DeclareLaunchArgument("launch_sim", default_value="true"),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        DeclareLaunchArgument("enable_rt", default_value="false"),
        DeclareLaunchArgument("rt_priority", default_value="80"),
        DeclareLaunchArgument("cm_cpu_core", default_value="1"),
        DeclareLaunchArgument("sim_cpu_core", default_value="2"),
        OpaqueFunction(function=_start_nodes),
    ])
