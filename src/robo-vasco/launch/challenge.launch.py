from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time", default_value="true",
        description="Usa o relogio da simulacao (/clock).",
    )
    auto_start_arg = DeclareLaunchArgument(
        "auto_start", default_value="true",
        description="Chama /challenge04/start automaticamente ao iniciar.",
    )
    goal_frame_arg = DeclareLaunchArgument(
        "goal_frame", default_value="map",
        description="Frame de referencia dos objetivos enviados ao Nav2.",
    )
    map_arg = DeclareLaunchArgument(
        "map", default_value="maps/warehouse_map.yaml",
        description="Caminho do mapa (yaml).",
    )
    params_arg = DeclareLaunchArgument(
        "params_file",
        default_value=PathJoinSubstitution(
            [FindPackageShare("nav2_bringup"), "params", "nav2_params.yaml"]
        ),
        description="Arquivo de parametros do Nav2.",
    )

    use_sim_time = LaunchConfiguration("use_sim_time")
    auto_start = LaunchConfiguration("auto_start")
    goal_frame = LaunchConfiguration("goal_frame")

    # --- Spawn do robo (sem SLAM, pois usamos o mapa salvo com Nav2) ---
    spawn_robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("robo-vasco"), "launch", "spawn.launch.py"]
            )
        ),
        launch_arguments={"use_slam": "false"}.items(),
    )

    # --- Nav2 (equivalente ao run_nav2.sh) ---
    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("nav2_bringup"), "launch", "bringup_launch.py"]
            )
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "map": LaunchConfiguration("map"),
            "params_file": LaunchConfiguration("params_file"),
        }.items(),
    )

    # --- Nos do desafio ---
    planner_node = Node(
        package="robo-vasco", executable="planner_node", name="planner_node",
        output="screen",
        parameters=[{"use_sim_time": use_sim_time, "auto_start": auto_start}],
    )
    navegation_bridge = Node(
        package="robo-vasco", executable="navegation_bridge", name="navegation_bridge",
        output="screen",
        parameters=[{"use_sim_time": use_sim_time, "goal_frame": goal_frame}],
    )
    obstacle_handler = Node(
        package="robo-vasco", executable="obstacle_handler", name="obstacle_handler",
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "stop_distance": 0.4,
            "front_angle_deg": 45.0,
            "emergency_stop": True,
        }],
    )

    return LaunchDescription([
        use_sim_time_arg, auto_start_arg, goal_frame_arg, map_arg, params_arg,
        spawn_robot,
        nav2_bringup,
        planner_node, navegation_bridge, obstacle_handler,
    ])