"""The Nav2 servers of the example UGV, as the vehicle runs them.

    ros2 launch ugv_nav2_bringup navigation.launch.py [namespace:=] [use_sim_time:=false] \\
        [params_file:=...] [autostart:=true] [log_level:=info]

The vehicle's own navigation launch (what nav2_bringup's navigation_launch.py does for the
TurtleBot demos, without the demo's simulation and visualisation dependencies): one process per
server, all under the lifecycle manager, with the parameters of config/nav2.yaml. Topics are
remapped exactly as Nav2 expects: the controller and the behaviours publish `cmd_vel_nav`, the
velocity smoother reads it and publishes `cmd_vel_smoothed`, the collision monitor publishes
`cmd_vel_safe`, and the vehicle's loss-of-link failsafe (`link_monitor`, outside the lifecycle
manager) publishes the vehicle's `cmd_vel`: it holds the vehicle in place while the ground
station's heartbeat is missing. The bringup watchdog (`bringup_watchdog`, also outside the
manager) retries the bringup when the manager aborts it after one lost transition call, which
it does not retry itself; the manager starts `MANAGER_DELAY_S` after the watchdog's process so
its abort line on `/rosout` always has a listener (the manager carries its namespace and
`use_sim_time` itself: an action run later by a timer is outside the group's scope). Under a
`namespace` the parameter file is rewritten with the
namespace as its root key (nav2_common's RewrittenYaml, as nav2_bringup does): a ROS 2 parameter
file names its nodes, and `controller_server:` reaches `/controller_server` only, not
`/ugv1/controller_server`. Before that, the marker `<robot_namespace>` in the file becomes the
namespace with a leading slash (nothing without one; nav2_common's ReplaceString, as nav2_bringup
does): the costmaps' scan topic must be absolute, because each costmap is a node of its own under
`local_costmap/` or `global_costmap/`, where a relative `scan` names a topic nobody publishes and
the obstacle layer marks nothing (the controller then drives on the planner's path alone).
"""

from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.event_handlers import OnProcessStart
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node, PushRosNamespace, SetParameter
from launch_ros.descriptions import ParameterFile
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import ReplaceString, RewrittenYaml

from launch import LaunchDescription

MANAGER_DELAY_S = 3.0
"""Seconds between the watchdog's process start and the lifecycle manager's."""

SERVERS = [
    # (package, executable, node name, extra remappings)
    ("nav2_controller", "controller_server", "controller_server", [("cmd_vel", "cmd_vel_nav")]),
    ("nav2_smoother", "smoother_server", "smoother_server", []),
    ("nav2_planner", "planner_server", "planner_server", []),
    ("nav2_behaviors", "behavior_server", "behavior_server", [("cmd_vel", "cmd_vel_nav")]),
    ("nav2_bt_navigator", "bt_navigator", "bt_navigator", []),
    ("nav2_waypoint_follower", "waypoint_follower", "waypoint_follower", []),
    (
        "nav2_velocity_smoother",
        "velocity_smoother",
        "velocity_smoother",
        [("cmd_vel", "cmd_vel_nav")],
    ),
    ("nav2_collision_monitor", "collision_monitor", "collision_monitor", []),
]


def generate_launch_description() -> LaunchDescription:
    namespace = LaunchConfiguration("namespace")
    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")
    log_level = LaunchConfiguration("log_level")
    # `<robot_namespace>` in the parameter file: `/ugv1` under a namespace, nothing without one.
    namespace_prefix = PythonExpression(["'/' + '", namespace, "' if '", namespace, "' else ''"])
    params = ParameterFile(
        RewrittenYaml(
            source_file=ReplaceString(
                source_file=LaunchConfiguration("params_file"),
                replacements={"<robot_namespace>": namespace_prefix},
            ),
            param_rewrites={},
            root_key=namespace,
            convert_types=True,
        ),
        allow_substs=True,
    )
    # Nav2 publishes TF through relative names so a namespace can be prepended.
    remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]
    arguments = [
        DeclareLaunchArgument("namespace", default_value="", description="top-level namespace"),
        DeclareLaunchArgument("use_sim_time", default_value="false", description="clock"),
        DeclareLaunchArgument(
            "params_file",
            default_value=PathJoinSubstitution(
                [FindPackageShare("ugv_nav2_bringup"), "config", "nav2.yaml"]
            ),
            description="parameters of every server",
        ),
        DeclareLaunchArgument(
            "autostart", default_value="true", description="configure and activate the servers"
        ),
        DeclareLaunchArgument("log_level", default_value="info", description="log level"),
    ]
    nodes = [
        Node(
            package=package,
            executable=executable,
            name=name,
            output="screen",
            respawn_delay=2.0,
            parameters=[params],
            arguments=["--ros-args", "--log-level", log_level],
            remappings=remappings + extra,
        )
        for package, executable, name, extra in SERVERS
    ]
    link_monitor = Node(
        package="ugv_nav2_bringup",
        executable="link_monitor",
        name="link_monitor",
        output="screen",
        parameters=[params],
        arguments=["--ros-args", "--log-level", log_level],
        remappings=[("cmd_vel_in", "cmd_vel_safe"), ("cmd_vel_out", "cmd_vel")],
    )
    bringup_watchdog = Node(
        package="ugv_nav2_bringup",
        executable="bringup_watchdog",
        name="bringup_watchdog",
        output="screen",
        arguments=["--ros-args", "--log-level", log_level],
        parameters=[
            {
                "manager": "lifecycle_manager_navigation",
                "node_names": [name for _, _, name, _ in SERVERS],
            },
        ],
    )
    lifecycle_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_navigation",
        namespace=namespace,
        output="screen",
        arguments=["--ros-args", "--log-level", log_level],
        parameters=[
            {
                "autostart": autostart,
                "node_names": [name for _, _, name, _ in SERVERS],
                "use_sim_time": use_sim_time,
            },
        ],
    )
    # The manager after the watchdog: its abort line is published once, a few seconds into the
    # bringup, and a watchdog still subscribing would miss it (issue #103).
    manager_after_watchdog = RegisterEventHandler(
        OnProcessStart(
            target_action=bringup_watchdog,
            on_start=[TimerAction(period=MANAGER_DELAY_S, actions=[lifecycle_manager])],
        )
    )
    group = GroupAction(
        [
            PushRosNamespace(namespace),
            SetParameter("use_sim_time", use_sim_time),
            *nodes,
            link_monitor,
            bringup_watchdog,
        ]
    )
    return LaunchDescription(
        [
            SetEnvironmentVariable("RCUTILS_LOGGING_BUFFERED_STREAM", "1"),
            *arguments,
            manager_after_watchdog,
            group,
        ]
    )
