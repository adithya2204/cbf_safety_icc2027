"""SLAM next to the tracer, on the same /scan and /odom, plus an RViz view of both maps.

    ros2 launch icc2027/launch/slam_compare.launch.py                    # Cartographer
    ros2 launch icc2027/launch/slam_compare.launch.py slam:=slam_toolbox
    ros2 launch icc2027/launch/slam_compare.launch.py use_sim_time:=true # Gazebo or bag replay
    ros2 launch icc2027/launch/slam_compare.launch.py rviz:=false        # Pi replay

Cartographer is started through TurtleBot3's own launch file (turtlebot3_cartographer,
its LDS configuration, 0.05 m grid), so nothing in it is tuned by us; that launch file opens
its own RViz window as well. slam_toolbox uses icc2027/config/slam_toolbox_params.yaml.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))
ICC = os.path.dirname(HERE)


def _setup(context):
    slam = LaunchConfiguration('slam').perform(context)
    sim = LaunchConfiguration('use_sim_time').perform(context)
    actions = []
    if slam == 'cartographer':
        share = get_package_share_directory('turtlebot3_cartographer')
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'cartographer.launch.py')),
            launch_arguments={'use_sim_time': sim}.items()))
    elif slam == 'slam_toolbox':
        share = get_package_share_directory('slam_toolbox')
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'online_async_launch.py')),
            launch_arguments={'use_sim_time': sim,
                              'slam_params_file': LaunchConfiguration('slam_params').perform(
                                  context)}.items()))
    else:
        raise RuntimeError(f'slam:={slam}: use cartographer or slam_toolbox')
    if LaunchConfiguration('rviz').perform(context).lower() == 'true':
        actions.append(Node(package='rviz2', executable='rviz2', name='icc2027_rviz',
                            arguments=['-d', LaunchConfiguration('rviz_config').perform(context)],
                            parameters=[{'use_sim_time': sim.lower() == 'true'}],
                            output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('slam', default_value='cartographer',
                              description='cartographer or slam_toolbox'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'slam_params', default_value=os.path.join(ICC, 'config', 'slam_toolbox_params.yaml')),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('rviz_config',
                              default_value=os.path.join(ICC, 'rviz', 'icc2027_compare.rviz')),
        OpaqueFunction(function=_setup),
    ])
