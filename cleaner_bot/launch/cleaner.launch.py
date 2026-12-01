"""Industrial cleaner: Gazebo warehouse + robot + bridge + (SLAM | AMCL) + Nav2 + cleaning nodes.

  # saved ground-truth map + AMCL (recommended: the whole floor is known from the start)
  ros2 launch cleaner_bot cleaner.launch.py map:=$(ros2 pkg prefix cleaner_bot)/share/cleaner_bot/maps/warehouse.yaml

  # SLAM: only the floor the lidar has already seen gets planned
  ros2 launch cleaner_bot cleaner.launch.py

  # start the job automatically as soon as Nav2 is up, no Gazebo GUI
  ros2 launch cleaner_bot cleaner.launch.py map:=... auto_start:=true headless:=true

  # unknown building: SLAM + explore it on its own, save the map, then clean it
  ros2 launch cleaner_bot cleaner.launch.py explore:=true

Then:  ros2 service call /cleaner/start std_srvs/srv/Trigger
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, TimerAction)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('cleaner_bot')
    ros_gz = get_package_share_directory('ros_gz_sim')
    slam_pkg = get_package_share_directory('slam_toolbox')
    nav2_pkg = get_package_share_directory('nav2_bringup')

    xacro_file = os.path.join(pkg, 'urdf', 'cleaner.urdf.xacro')
    bridge_cfg = os.path.join(pkg, 'config', 'bridge.yaml')
    nav2_params = os.path.join(pkg, 'config', 'nav2_params.yaml')
    slam_params = os.path.join(pkg, 'config', 'slam_params.yaml')
    cleaner_params = os.path.join(pkg, 'config', 'cleaner.yaml')
    rviz_cfg = os.path.join(pkg, 'rviz', 'cleaner.rviz')

    map_yaml = LaunchConfiguration('map')
    use_map = IfCondition(PythonExpression(["'", map_yaml, "' != ''"]))
    use_slam = UnlessCondition(PythonExpression(["'", map_yaml, "' != ''"]))
    sim_time = {'use_sim_time': True}

    # ---------------- simulation ----------------
    gz_args = PythonExpression([
        "'-r -v2 ' + ('-s ' if '", LaunchConfiguration('headless'), "' == 'true' else '') + '",
        LaunchConfiguration('world'), "'"])
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items())

    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': ParameterValue(Command(['xacro ', xacro_file]),
                                                         value_type=str), **sim_time}],
        output='screen')

    spawn = Node(
        package='ros_gz_sim', executable='create',
        arguments=['-topic', 'robot_description', '-name', 'cleaner',
                   '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                   '-z', '0.05', '-Y', LaunchConfiguration('yaw')],
        output='screen')

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        parameters=[{'config_file': bridge_cfg, **sim_time}], output='screen')

    # ---------------- localization + navigation ----------------
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(slam_pkg, 'launch', 'online_async_launch.py')),
        launch_arguments={'slam_params_file': slam_params, 'use_sim_time': 'true'}.items(),
        condition=use_slam)

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_pkg, 'launch', 'localization_launch.py')),
        launch_arguments={'map': map_yaml, 'use_sim_time': 'true',
                          'params_file': nav2_params}.items(),
        condition=use_map)

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_pkg, 'launch', 'navigation_launch.py')),
        launch_arguments={'use_sim_time': 'true', 'params_file': nav2_params}.items())

    # ---------------- cleaner nodes ----------------
    def cleaner_node(name):
        return Node(package='cleaner_bot', executable=name, name=name,
                    parameters=[cleaner_params, sim_time], output='screen')

    # retry until the manager accepts (it refuses while the map or Nav2 is not up yet)
    explore = LaunchConfiguration('explore')
    service = PythonExpression(["'explore' if '", explore, "' == 'true' else 'start'"])
    auto_start = TimerAction(period=20.0, actions=[ExecuteProcess(
        cmd=['bash', '-c', ['until ros2 service call /cleaner/', service,
                            ' std_srvs/srv/Trigger | grep -q "success=True"; do sleep 5; done; '
                            'echo "auto_start: ', service, ' started"']],
        output='screen')],
        condition=IfCondition(PythonExpression(["'", LaunchConfiguration('auto_start'),
                                                "' == 'true' or '", explore, "' == 'true'"])))

    rviz = Node(
        package='rviz2', executable='rviz2', arguments=['-d', rviz_cfg],
        parameters=[sim_time], condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='',
                              description='map .yaml for AMCL; empty = SLAM'),
        DeclareLaunchArgument('world', default_value=os.path.join(pkg, 'worlds', 'warehouse.sdf')),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('auto_start', default_value='false',
                              description='start the job as soon as Nav2 is up'),
        DeclareLaunchArgument('explore', default_value='false',
                              description='explore + map the building first (use without map:=), '
                                          'then clean'),
        # spawn on the charging dock; the map frame origin is this pose
        DeclareLaunchArgument('x', default_value='-9.5'),
        DeclareLaunchArgument('y', default_value='-6.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(pkg, '..')),
        gazebo, rsp, spawn, bridge,
        # wait for Gazebo + bridge so /clock and TF exist before SLAM/Nav2 start
        TimerAction(period=5.0, actions=[slam, localization, navigation]),
        cleaner_node('battery_sim'),
        cleaner_node('floor_filter'),
        cleaner_node('coverage_tracker'),
        cleaner_node('cleaning_manager'),
        auto_start,
        rviz,
    ])
