import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("robo-vasco")
    urdf_path = os.path.join(pkg_share, "urdf")
    urdf_file = os.path.join(pkg_share, "urdf", "vasco_robot.urdf")
    pid_config = os.path.join(pkg_share, "config", "trajectory_params.yaml")
    ekf_config = os.path.join(pkg_share, "config", "ekf.yaml")

    open_gazebo_arg = DeclareLaunchArgument(
        "open_gazebo",
        default_value="false",
        description="Se true, abre o Gazebo. Se false, assume que o Gazebo já está rodando.",
    )
    use_slam_arg = DeclareLaunchArgument(
        "use_slam",
        default_value="true",
        description="Se true, inicia o slam_toolbox em modo mapeamento.",
    )

    open_gazebo = LaunchConfiguration("open_gazebo")
    use_slam = LaunchConfiguration("use_slam")

    set_gazebo_model_path = SetEnvironmentVariable(
        name="GAZEBO_MODEL_PATH",
        value=urdf_path + ":" + os.environ.get("GAZEBO_MODEL_PATH", ""),
    )

    gazebo = ExecuteProcess(
        cmd=[
            "gazebo",
            "--verbose",
            "-s",
            "libgazebo_ros_init.so",
            "-s",
            "libgazebo_ros_factory.so",
        ],
        output="screen",
        sigterm_timeout="15.0",
        sigkill_timeout="10.0",
        condition=IfCondition(open_gazebo),
    )

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[
            {
                "robot_description": Command(["xacro ", urdf_file]),
                "use_sim_time": True,
            }
        ],
    )

    spawn_entity = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=[
            "-entity",
            "robo-vasco",
            "-topic",
            "robot_description",
            "-x",
            "0",
            "-y",
            "0",
            "-z",
            "0.1",
        ],
        output="screen",
    )

    load_joint_state_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster"],
    )

    load_diff_drive_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["diff_cont"],
    )

    ekf_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[ekf_config, {"use_sim_time": True}],
    )

    slam_toolbox_node = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        output="screen",
        condition=IfCondition(use_slam),
        parameters=[
            {
                "use_sim_time": True,
                "odom_frame": "odom",
                "map_frame": "map",
                "base_frame": "base_footprint",
                "scan_topic": "/scan",
                "mode": "mapping",
            }
        ],
    )

    return LaunchDescription(
        [
            open_gazebo_arg,
            use_slam_arg,
            set_gazebo_model_path,
            gazebo,
            robot_state_publisher_node,
            spawn_entity,
            RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=spawn_entity,
                    on_exit=[load_joint_state_broadcaster, load_diff_drive_controller],
                )
            ),
            RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=load_diff_drive_controller,
                    on_exit=[ekf_node, slam_toolbox_node],
                )
            ),
        ]
    )