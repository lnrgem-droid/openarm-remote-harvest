import os
import tempfile

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, LogInfo, OpaqueFunction,
                            SetEnvironmentVariable, Shutdown, TimerAction)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from remote_teleop_runtime.common import UnixDatagramClient, WATCHDOG_SOCKET, safety_command


def _urdf():
    share = get_package_share_directory("openarm_description")
    doc = xacro.process_file(
        os.path.join(share, "urdf", "robot", "v10.urdf.xacro"), mappings={"bimanual": "true", "oa1217": "kdl_right"})
    output = tempfile.NamedTemporaryFile(mode="w", delete=False, suffix=".urdf", prefix="openarm_remote_")
    output.write(doc.toxml())
    output.close()
    return output.name, os.path.join(share, "config", "arm", "v10", "joint_limits.yaml")


def _start_control_stack(context):
    urdf, limits = _urdf()
    pd_share = get_package_share_directory("openarm_gravity_pd_control")
    rt_share = get_package_share_directory("remote_teleop_runtime")
    debug_controller = LaunchConfiguration("debug_controller").perform(context).lower() == "true"
    startup_home = LaunchConfiguration("startup_home")
    probe = UnixDatagramClient(WATCHDOG_SOCKET)
    try:
        status = safety_command(probe, "status")
    finally:
        probe.close()
    if not status or status.get("state") not in {"INIT", "ALIGNING", "READY", "RUNNING", "FAULT", "E_STOP"}:
        return [
            LogInfo(msg="ERROR: follower watchdog did not return a valid health response; control stack was not started."),
            Shutdown(reason="follower watchdog health gate failed"),
        ]
    controller_prefix = "gdb -q --batch -ex run -ex 'thread apply all bt' --args" if debug_controller else None
    return [
        Node(package="openarm_gravity_pd_control", executable="openarm_gravity_pd_node",
             parameters=[os.path.join(pd_share, "config", "control_params.yaml"),
                         os.path.join(rt_share, "config", "bimanual_follower.yaml"),
                         {"urdf_path": urdf, "joint_limits_path": limits,
                          "right_arm_can": LaunchConfiguration("right_arm_can"),
                          "left_arm_can": LaunchConfiguration("left_arm_can"),
                          "startup_tracking_assist_enabled": LaunchConfiguration("tracking_candidate"),
                          "tracking_assist_enabled": LaunchConfiguration("tracking_candidate"),
                          "startup_use_tracking_gains": LaunchConfiguration("tracking_candidate"),
                          "startup_home": startup_home}],
             name="follower_gravity_pd", prefix=controller_prefix, output="screen"),
        Node(package="remote_teleop_runtime", executable="right-payload-comp",
             name="right_payload_comp", output="screen"),  # 2026-12-21 Claude payload comp
        Node(package="remote_teleop_runtime", executable="remote-teleop-follower",
             arguments=["--enable-left", "--rate", "250"], name="follower_gateway", output="screen"),
    ]


def _launch_actions(context):
    verified = LaunchConfiguration("reaction_verified").perform(context).lower() == "true"
    startup_home = LaunchConfiguration("startup_home").perform(context).lower() == "true"
    watchdog_args = ["--verified-reaction", "position_hold"] if verified else []
    action_timeout = LaunchConfiguration("network_action_timeout_ms").perform(context)
    if action_timeout not in ("150", "300"):
        raise ValueError("network_action_timeout_ms must be 150 or 300")
    watchdog_args += ["--network-action-timeout-ms", action_timeout]
    # Two arms initialize and home sequentially, so the normal 2 s liveness
    # grace would fault before the controller can send its first heartbeat.
    if startup_home:
        watchdog_args += ["--startup-grace-s", "35"]
    return [
        Node(package="remote_teleop_follower_safety",
             executable="remote-teleop-follower-watchdog",
             arguments=watchdog_args, output="screen"),
        TimerAction(period=1.0, actions=[OpaqueFunction(function=_start_control_stack)]),
    ]


def generate_launch_description():
    return LaunchDescription([
        SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1"),
        DeclareLaunchArgument("reaction_verified", default_value="false",
            description="Set true only after the supervised command-refresh hold test passes"),
        DeclareLaunchArgument("debug_controller", default_value="false",
            description="Run the controller under gdb and print a backtrace if it exits"),
        DeclareLaunchArgument("tracking_candidate", default_value="false",
            description="Opt-in simulation-tested bounded tracking correction"),
        DeclareLaunchArgument("startup_home", default_value="true",
            description="Explicitly move both follower arms to existing encoder q=0 at startup"),
        DeclareLaunchArgument("right_arm_can", default_value="can1",
            description="Right follower CAN interface; old desktop test uses can0"),
        DeclareLaunchArgument("left_arm_can", default_value="can2",
            description="Left follower CAN interface; old desktop test uses can1"),
        DeclareLaunchArgument("network_action_timeout_ms", default_value="150",
            description="Action fault latch: 150 ms normally, 300 ms for supervised diagnostics; 100 ms motion freshness gate is unchanged"),
        OpaqueFunction(function=_launch_actions),
    ])
