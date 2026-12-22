"""Cartographer pure localisation on a saved .pbstream, in place of AMCL (control panel:
위치 추정 = Active SLAM).

    ros2 launch ieee_aslam active_slam_launch.py map:=<maps>/<name>.yaml

Needs <name>.carto.yaml next to <name>.yaml (made by `ros2 run ieee_aslam align_map`), which
names the .pbstream and where Cartographer's map frame sits on this map. Publishes:
  map -> carto_map (static, from <name>.carto.yaml), carto_map -> odom (Cartographer, 50 Hz),
  /map (map_server, the same map as with AMCL), /amcl_pose (carto_bridge, for pure_pursuit).
global_localize finds the start pose by scan matching and sends it on /initialpose, which
carto_bridge turns into a new localisation trajectory (RViz "2D Pose Estimate" works the same).
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    map_yaml = os.path.abspath(LaunchConfiguration('map').perform(context))
    sim = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    align_file = os.path.splitext(map_yaml)[0] + '.carto.yaml'
    if not os.path.exists(align_file):
        raise RuntimeError(
            f'{align_file} 없음: 이 맵용 Cartographer 맵이 아직 없어요. carto_mapping_launch.py로 '
            f'맵을 만들고 save_carto_map.sh <이름> <이 맵 이름> 으로 저장, 정렬하세요.')
    with open(align_file) as f:
        al = yaml.safe_load(f)
    pbstream = os.path.join(os.path.dirname(map_yaml), al['pbstream'])
    if not os.path.exists(pbstream):
        raise RuntimeError(f'{pbstream} 없음 ({align_file}에 적힌 파일)')
    config = os.path.join(get_package_share_directory('ieee_aslam'), 'config')
    common = {'use_sim_time': sim}
    return [
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[{'yaml_filename': map_yaml}, common]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', output='screen',
             parameters=[{'autostart': True, 'node_names': ['map_server']}, common]),
        Node(package='tf2_ros', executable='static_transform_publisher', name='map_to_carto_map',
             arguments=['--x', str(al['x']), '--y', str(al['y']), '--yaw', str(al['yaw']),
                        '--frame-id', 'map', '--child-frame-id', 'carto_map'],
             parameters=[common]),
        Node(package='cartographer_ros', executable='cartographer_node', name='cartographer_node',
             output='screen', parameters=[common],
             arguments=['-configuration_directory', config,
                        '-configuration_basename', 'carto_localization.lua',
                        '-load_state_filename', pbstream, '--minloglevel', '1']),
        Node(package='ieee_aslam', executable='carto_bridge', name='carto_bridge', output='screen',
             parameters=[{'configuration_directory': config,
                          'configuration_basename': 'carto_localization.lua',
                          'initial_pose': [float(LaunchConfiguration(n).perform(context))
                                           for n in ('x', 'y', 'yaw')]}, common]),
        Node(package='waypoint_nav', executable='global_localize', name='global_localize',
             output='screen', condition=IfCondition(LaunchConfiguration('auto')),
             parameters=[{'map': map_yaml}, common]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', description='slam_toolbox map .yaml (absolute path)'),
        DeclareLaunchArgument('auto', default_value='true',
                              description='find the start pose by scan matching'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        # start pose in the map frame (all 0: none; Cartographer starts at its own map origin)
        *[DeclareLaunchArgument(n, default_value='0.0') for n in ('x', 'y', 'yaw')],
        OpaqueFunction(function=nodes),
    ])
