"""Build a Cartographer map (instead of slam_toolbox). Save with ~/MAGP/MAGP/save_carto_map.sh.

Live on the car:   ros2 launch ieee_aslam carto_mapping_launch.py
From a bag:        ros2 launch ieee_aslam carto_mapping_launch.py from_bag:=true use_sim_time:=true
                   ros2 bag play <bag> --clock --topics /scan /odom /tf_static
                   (no /tf from the bag: Cartographer makes map -> odom -> base_link from /odom)
Do not run slam_toolbox or AMCL at the same time: both would publish map -> odom.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    bag = LaunchConfiguration('from_bag').perform(context).lower() == 'true'
    sim = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    config = os.path.join(get_package_share_directory('ieee_aslam'), 'config')
    lua = 'carto_mapping_bag.lua' if bag else 'carto_mapping.lua'
    return [
        Node(package='cartographer_ros', executable='cartographer_node', name='cartographer_node',
             output='screen', parameters=[{'use_sim_time': sim}],
             arguments=['-configuration_directory', config, '-configuration_basename', lua,
                        '--minloglevel', '1']),
        Node(package='cartographer_ros', executable='cartographer_occupancy_grid_node',
             name='cartographer_occupancy_grid_node', output='screen',
             parameters=[{'use_sim_time': sim}], arguments=['-resolution', '0.05']),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('from_bag', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=nodes),
    ])
