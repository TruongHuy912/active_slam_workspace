import os
from os import pathsep
from pathlib import Path
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import Command, LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


AWS_BOOKSTORE_WORLD_ROOT = Path("external_worlds") / "aws-robomaker-bookstore-world"
AWS_BOOKSTORE_WORLD = AWS_BOOKSTORE_WORLD_ROOT / "worlds" / "bookstore.world"
AWS_BOOKSTORE_MODELS = AWS_BOOKSTORE_WORLD_ROOT / "models"
AWS_BOOKSTORE_RUNTIME_WORLD = Path(os.environ.get("TMPDIR", "/tmp")) / "bumperbot_bookstore_dart.world"


def _prepend_unique(paths, existing_value):
    values = []
    seen = set()

    for value in [*paths, *(existing_value.split(pathsep) if existing_value else [])]:
        if not value:
            continue

        normalized = os.path.normpath(value)
        if normalized in seen:
            continue

        values.append(value)
        seen.add(normalized)

    return pathsep.join(values)


def _find_bookstore_root(bumperbot_description):
    share_path = Path(bumperbot_description).resolve()
    search_roots = [Path.cwd().resolve(), *share_path.parents]

    for root in search_roots:
        if (root / AWS_BOOKSTORE_WORLD).is_file():
            return root

    checked_paths = [str(root / AWS_BOOKSTORE_WORLD) for root in search_roots]
    raise RuntimeError(
        "world_name:=bookstore was requested, but the AWS Bookstore world was not found. "
        "Checked: " + ", ".join(checked_paths)
    )


def _bookstore_runtime_world(source_world):
    world_text = source_world.read_text()
    world_text = world_text.replace(
        '<physics default="0" name="default_physics" type="ode">',
        '<physics default="0" name="default_physics" type="dart">',
        1,
    )

    AWS_BOOKSTORE_RUNTIME_WORLD.write_text(world_text)
    return AWS_BOOKSTORE_RUNTIME_WORLD


def _launch_gazebo(context, bumperbot_description):
    world_name = context.perform_substitution(LaunchConfiguration("world_name"))
    package_share = Path(bumperbot_description).resolve()

    resource_paths = [
        str(package_share.parent),
        str(package_share / "models"),
    ]

    if world_name == "bookstore":
        workspace_root = _find_bookstore_root(bumperbot_description)
        source_world = workspace_root / AWS_BOOKSTORE_WORLD
        world_path = _bookstore_runtime_world(source_world)
        resource_paths.append(str(workspace_root / AWS_BOOKSTORE_WORLD_ROOT))
        resource_paths.append(str(workspace_root / AWS_BOOKSTORE_MODELS))
    else:
        world_path = package_share / "worlds" / f"{world_name}.world"

    gz_resource_path = _prepend_unique(resource_paths, os.environ.get("GZ_SIM_RESOURCE_PATH"))
    ign_resource_path = _prepend_unique(resource_paths, os.environ.get("IGN_GAZEBO_RESOURCE_PATH"))

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory("ros_gz_sim"), "launch"),
            "/gz_sim.launch.py",
        ]),
        launch_arguments={
            "gz_args": f"{world_path} -v 4 -r",
        }.items()
    )

    return [
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", gz_resource_path),
        SetEnvironmentVariable("IGN_GAZEBO_RESOURCE_PATH", ign_resource_path),
        gazebo,
    ]


def generate_launch_description():
    bumperbot_description = get_package_share_directory("bumperbot_description")

    model_arg = DeclareLaunchArgument(
        name="model", default_value=os.path.join(
                bumperbot_description, "urdf", "bumperbot.urdf.xacro"
            ),
        description="Absolute path to robot urdf file"
    )

    world_name_arg = DeclareLaunchArgument(name="world_name", default_value="empty")

    gazebo = OpaqueFunction(function=_launch_gazebo, args=[bumperbot_description])

    ros_distro = os.environ["ROS_DISTRO"]
    is_ignition = "True" if ros_distro == "humble" else "False"

    robot_description = ParameterValue(Command([
            "xacro ",
            LaunchConfiguration("model"),
            " is_ignition:=",
            is_ignition
        ]),
        value_type=str
    )

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description,
                     "use_sim_time": True}]
    )

    gz_spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=["-topic", "robot_description",
                   "-name", "bumperbot"],
    )

    gz_ros2_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/imu@sensor_msgs/msg/Imu[gz.msgs.IMU",
            "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan"
        ],
        remappings=[
            ('/imu', '/imu/out'),
        ]
    )

    return LaunchDescription([
        model_arg,
        world_name_arg,
        gazebo,
        robot_state_publisher_node,
        gz_spawn_entity,
        gz_ros2_bridge
    ])
