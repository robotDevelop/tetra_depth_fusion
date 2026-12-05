"""Saved-map navigation by default; slam:=true enables Cartographer mapping.

Start tetra_bringup separately. Saved-map mode uses map_server and AMCL.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.substitutions import FindPackageShare
from tetra_navigation2.experiment_launch import experiment_arguments, experiment_configurations


def generate_launch_description():
    navigation = FindPackageShare('tetra_navigation2')
    cartographer = FindPackageShare('tetra_cartographer')

    def include(share, filename, arguments, condition=None):
        # Child launch arguments (notably Cartographer's use_rviz=false)
        # must not overwrite the parent or sibling launch configurations.
        return GroupAction(actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([share, 'launch', filename])),
            launch_arguments=arguments.items())], condition=condition)

    return LaunchDescription([
        *experiment_arguments(),
        DeclareLaunchArgument('slam', default_value='false',
                              description='true: Cartographer mapping; false: saved map + AMCL'),
        DeclareLaunchArgument('map_name', default_value='my_map.yaml',
                              description='Saved YAML in tetra_navigation2/maps'),
        DeclareLaunchArgument('map', default_value=PathJoinSubstitution([
            navigation, 'maps', LaunchConfiguration('map_name')]),
            description='Map YAML path; overrides map_name'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('params_file', default_value=PathJoinSubstitution([
            navigation, 'params', 'navigation.yaml'])),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('use_composition', default_value='false'),
        DeclareLaunchArgument('local_planner', default_value='dwb',
                              choices=['dwb', 'mppi', 'rpp', 'custom'],
                              description='Controller algorithm; custom keeps params_file controllers'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        LogInfo(condition=UnlessCondition(LaunchConfiguration('slam')),
                msg=['Saved map: ', LaunchConfiguration('map'),
                     ' | Set the actual robot pose using RViz 2D Pose Estimate; '
                     'AMCL publishes map->odom after initialization and laser input.']),
        include(cartographer, 'cartographer.launch.py', {
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'use_rviz': 'false',
        }, condition=IfCondition(LaunchConfiguration('slam'))),
        include(navigation, 'tetra_navigation.launch.py', {
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'params_file': LaunchConfiguration('params_file'),
            'autostart': LaunchConfiguration('autostart'),
            'use_composition': LaunchConfiguration('use_composition'),
            'local_planner': LaunchConfiguration('local_planner'),
            'map': LaunchConfiguration('map'),
            'use_localization': PythonExpression([
                "'", LaunchConfiguration('slam'), "'.lower() != 'true'"]),
            **experiment_configurations(),
        }),
        include(navigation, 'rviz_launch.py', {
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }, condition=IfCondition(LaunchConfiguration('use_rviz'))),
    ])
