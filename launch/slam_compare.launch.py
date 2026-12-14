"""SLAM next to the tracer, on the same /scan and /odom, plus an RViz view of both maps.

    ros2 launch icc2027/launch/slam_compare.launch.py                    # Cartographer
    ros2 launch icc2027/launch/slam_compare.launch.py slam:=slam_toolbox
    ros2 launch icc2027/launch/slam_compare.launch.py use_sim_time:=true # Gazebo or bag replay
    ros2 launch icc2027/launch/slam_compare.launch.py rviz:=false        # Pi replay
    ros2 launch icc2027/launch/slam_compare.launch.py resolution:=0.01   # 0.01 m grid

Cartographer is started through TurtleBot3's own launch file (turtlebot3_cartographer,
its LDS configuration), so nothing in its mapping is tuned by us. `resolution` and
`publish_period_sec` are passed to that file's own arguments of the same names: they set the
cell size and period of the PUBLISHED /map only. Cartographer's submaps stay at their
configured 0.05 m, so a 0.01 m /map is the same map drawn on a finer grid (bigger, not more
detailed). For slam_toolbox, `resolution` is its mapping resolution. TurtleBot3's own RViz
window is off by default (cartographer_rviz:=true to show it).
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
            launch_arguments={
                'use_sim_time': sim,
                'resolution': LaunchConfiguration('resolution').perform(context),
                'publish_period_sec': LaunchConfiguration('publish_period_sec').perform(context),
                'use_rviz': LaunchConfiguration('cartographer_rviz').perform(context),
            }.items()))
    elif slam == 'slam_toolbox':
        actions.append(Node(
            package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
            output='screen',
            parameters=[LaunchConfiguration('slam_params').perform(context),
                        {'use_sim_time': sim.lower() == 'true',
                         'resolution': float(
                             LaunchConfiguration('resolution').perform(context))}]))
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
        DeclareLaunchArgument('resolution', default_value='0.05',
                              description='grid cell size of /map (m)'),
        DeclareLaunchArgument('publish_period_sec', default_value='1.0',
                              description='Cartographer /map period (s)'),
        DeclareLaunchArgument('cartographer_rviz', default_value='false',
                              description="TurtleBot3's own Cartographer RViz window"),
        DeclareLaunchArgument('rviz_config',
                              default_value=os.path.join(ICC, 'rviz', 'icc2027_compare.rviz')),
        OpaqueFunction(function=_setup),
    ])
