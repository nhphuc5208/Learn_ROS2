"""Day 5/7 - Drop an extra obstacle box into a running Gazebo.

  ros2 launch my_robot_description spawn_obstacle.launch.py x:=1.5 y:=0.0
  ros2 launch my_robot_description spawn_obstacle.launch.py name:=box2 x:=-4.0 y:=1.0 size:=0.6
  ros2 launch my_robot_description spawn_obstacle.launch.py world:=warehouse x:=0.5 y:=0.2   # cleaner_bot
  ros2 launch my_robot_description spawn_obstacle.launch.py world:=warehouse height:=0.15 ...  # low box

Remove: gz service -s /world/<world>/remove --reqtype gz.msgs.Entity \
          --reptype gz.msgs.Boolean --timeout 2000 --req 'name: "box1" type: MODEL'
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _spawn(context):
    name = LaunchConfiguration('name').perform(context)
    size = float(LaunchConfiguration('size').perform(context))
    height = float(LaunchConfiguration('height').perform(context))
    x = LaunchConfiguration('x').perform(context)
    y = LaunchConfiguration('y').perform(context)
    world = LaunchConfiguration('world').perform(context)
    sdf = f"""<?xml version="1.0"?>
<sdf version="1.10">
  <model name="{name}">
    <static>true</static>
    <link name="link">
      <collision name="c"><geometry><box><size>{size} {size} {height}</size></box></geometry></collision>
      <visual name="v">
        <geometry><box><size>{size} {size} {height}</size></box></geometry>
        <material><ambient>0.8 0.1 0.1 1</ambient><diffuse>0.8 0.1 0.1 1</diffuse></material>
      </visual>
    </link>
  </model>
</sdf>"""
    return [Node(
        package='ros_gz_sim', executable='create',
        arguments=['-world', world, '-name', name, '-string', sdf,
                   '-x', x, '-y', y, '-z', str(height / 2)],
        output='screen',
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('name', default_value='box1'),
        DeclareLaunchArgument('world', default_value='factory',
                              description='Gazebo world name (<world name=...> in the .sdf)'),
        DeclareLaunchArgument('x', default_value='1.5'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('size', default_value='0.5'),
        DeclareLaunchArgument('height', default_value='1.0',
                              description='box height [m]; e.g. 0.15 = empty pallet'),
        OpaqueFunction(function=_spawn),
    ])
