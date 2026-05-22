# Nav2 minimal launch for Go2 EDU — Foxy compatible
# Usage:
#   ros2 launch /go2_webrtc_ws/launch/nav2_minimal.launch.py \
#     map:=/go2_webrtc_ws/maps/mapa_nav2_v1.yaml
#
# Assumes SLAM pipeline is already running (provides /scan, /odom, TFs).
# This launch adds: map_server, amcl, controller, planner, recoveries, bt_navigator.
# Controller publishes to cmd_vel_out (remap) so go2_driver_node receives commands.

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def generate_launch_description():

    nav2_params_file = "/go2_webrtc_ws/config/nav2_params.yaml"

    # Foxy BT XML — resolve at parse time
    bt_xml = os.path.join(
        get_package_share_directory("nav2_bt_navigator"),
        "behavior_trees",
        "navigate_w_replanning_and_recovery.xml",
    )

    # Launch configurations
    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")
    map_yaml = LaunchConfiguration("map")
    params_file = LaunchConfiguration("params_file")

    # Substitutions applied to the YAML at runtime
    param_substitutions = {
        "use_sim_time": use_sim_time,
        "yaml_filename": map_yaml,
        "default_bt_xml_filename": bt_xml,
        "autostart": autostart,
    }

    configured_params = RewrittenYaml(
        source_file=params_file,
        root_key="",
        param_rewrites=param_substitutions,
        convert_types=True,
    )

    # TF remappings (standard Nav2 practice)
    remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]

    # Lifecycle nodes — order matters for startup
    localization_nodes = ["map_server", "amcl"]
    navigation_nodes = [
        "controller_server",
        "planner_server",
        "recoveries_server",
        "bt_navigator",
        "waypoint_follower",
    ]

    return LaunchDescription(
        [
            SetEnvironmentVariable("RCUTILS_LOGGING_BUFFERED_STREAM", "1"),
            # --- Launch arguments ---
            DeclareLaunchArgument(
                "map",
                default_value="/go2_webrtc_ws/maps/mapa_nav2_v1.yaml",
                description="Full path to map yaml",
            ),
            DeclareLaunchArgument(
                "use_sim_time", default_value="false",
            ),
            DeclareLaunchArgument(
                "autostart", default_value="true",
            ),
            DeclareLaunchArgument(
                "params_file",
                default_value=nav2_params_file,
            ),
            # === LOCALIZATION ===
            Node(
                package="nav2_map_server",
                executable="map_server",
                name="map_server",
                output="screen",
                parameters=[configured_params],
                remappings=remappings,
            ),
            Node(
                package="nav2_amcl",
                executable="amcl",
                name="amcl",
                output="screen",
                parameters=[configured_params],
                remappings=remappings,
            ),
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_localization",
                output="screen",
                parameters=[
                    {"use_sim_time": use_sim_time},
                    {"autostart": autostart},
                    {"node_names": localization_nodes},
                ],
            ),
            # === NAVIGATION ===
            Node(
                package="nav2_controller",
                executable="controller_server",
                output="screen",
                parameters=[configured_params],
                remappings=remappings + [("cmd_vel", "cmd_vel_out")],
            ),
            Node(
                package="nav2_planner",
                executable="planner_server",
                name="planner_server",
                output="screen",
                parameters=[configured_params],
                remappings=remappings,
            ),
            Node(
                package="nav2_recoveries",
                executable="recoveries_server",
                name="recoveries_server",
                output="screen",
                parameters=[configured_params],
                remappings=remappings,
            ),
            Node(
                package="nav2_bt_navigator",
                executable="bt_navigator",
                name="bt_navigator",
                output="screen",
                parameters=[configured_params],
                remappings=remappings,
            ),
            Node(
                package="nav2_waypoint_follower",
                executable="waypoint_follower",
                name="waypoint_follower",
                output="screen",
                parameters=[configured_params],
                remappings=remappings,
            ),
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_navigation",
                output="screen",
                parameters=[
                    {"use_sim_time": use_sim_time},
                    {"autostart": autostart},
                    {"node_names": navigation_nodes},
                ],
            ),
        ]
    )
