import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    planner_profile = LaunchConfiguration("planner_profile")
    controller_profile = LaunchConfiguration("controller_profile")
    lifecycle_nodes = ["controller_server", "planner_server", "smoother_server", "bt_navigator", "behavior_server"]
    bumperbot_navigation_pkg = get_package_share_directory("bumperbot_navigation")

    use_sim_time_arg = DeclareLaunchArgument("use_sim_time", default_value="true")
    planner_profile_arg = DeclareLaunchArgument(
        "planner_profile",
        default_value="smac",
        description="Experimental planner profile: smac or navfn. Test smac first.",
    )
    controller_profile_arg = DeclareLaunchArgument(
        "controller_profile",
        default_value="mppi",
        description="Experimental controller profile: mppi or rotation_shim_mppi.",
    )

    mppi_controller_config = os.path.join(
        bumperbot_navigation_pkg, "config", "controller_server_mppi_experimental.yaml"
    )
    rotation_shim_mppi_controller_config = os.path.join(
        bumperbot_navigation_pkg, "config", "controller_server_rotation_shim_mppi_experimental.yaml"
    )
    smac_planner_config = os.path.join(
        bumperbot_navigation_pkg, "config", "planner_server_mppi_experimental.yaml"
    )
    navfn_planner_config = os.path.join(
        bumperbot_navigation_pkg, "config", "planner_server_navfn_experimental.yaml"
    )

    nav2_controller_server_mppi = Node(
        package="nav2_controller",
        executable="controller_server",
        name="controller_server",
        output="screen",
        parameters=[mppi_controller_config, {"use_sim_time": use_sim_time}],
        condition=IfCondition(PythonExpression(["'", controller_profile, "' != 'rotation_shim_mppi'"])),
    )

    nav2_controller_server_rotation_shim_mppi = Node(
        package="nav2_controller",
        executable="controller_server",
        name="controller_server",
        output="screen",
        parameters=[rotation_shim_mppi_controller_config, {"use_sim_time": use_sim_time}],
        condition=IfCondition(PythonExpression(["'", controller_profile, "' == 'rotation_shim_mppi'"])),
    )

    nav2_planner_server_smac = Node(
        package="nav2_planner",
        executable="planner_server",
        name="planner_server",
        output="screen",
        parameters=[smac_planner_config, {"use_sim_time": use_sim_time}],
        condition=IfCondition(PythonExpression(["'", planner_profile, "' != 'navfn'"])),
    )

    nav2_planner_server_navfn = Node(
        package="nav2_planner",
        executable="planner_server",
        name="planner_server",
        output="screen",
        parameters=[navfn_planner_config, {"use_sim_time": use_sim_time}],
        condition=IfCondition(PythonExpression(["'", planner_profile, "' == 'navfn'"])),
    )

    nav2_behaviors = Node(
        package="nav2_behaviors",
        executable="behavior_server",
        name="behavior_server",
        output="screen",
        parameters=[
            os.path.join(bumperbot_navigation_pkg, "config", "behavior_server.yaml"),
            {"use_sim_time": use_sim_time},
        ],
    )

    nav2_bt_navigator = Node(
        package="nav2_bt_navigator",
        executable="bt_navigator",
        name="bt_navigator",
        output="screen",
        parameters=[
            os.path.join(bumperbot_navigation_pkg, "config", "bt_navigator.yaml"),
            {"use_sim_time": use_sim_time},
        ],
    )

    nav2_smoother_server = Node(
        package="nav2_smoother",
        executable="smoother_server",
        name="smoother_server",
        output="screen",
        parameters=[
            os.path.join(bumperbot_navigation_pkg, "config", "smoother_server.yaml"),
            {"use_sim_time": use_sim_time},
        ],
    )

    nav2_lifecycle_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_navigation",
        output="screen",
        parameters=[
            {"node_names": lifecycle_nodes},
            {"use_sim_time": use_sim_time},
            {"autostart": True},
        ],
    )

    return LaunchDescription([
        use_sim_time_arg,
        planner_profile_arg,
        controller_profile_arg,
        nav2_controller_server_mppi,
        nav2_controller_server_rotation_shim_mppi,
        nav2_planner_server_smac,
        nav2_planner_server_navfn,
        nav2_behaviors,
        nav2_bt_navigator,
        nav2_smoother_server,
        nav2_lifecycle_manager,
    ])
