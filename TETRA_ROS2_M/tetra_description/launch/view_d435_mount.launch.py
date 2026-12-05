"""Display the DS4-M and its D435 mount without starting hardware drivers."""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('tetra_description')
    description = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            share, 'launch', 'tetra_description.launch.py'])),
        launch_arguments={'camera_use_nominal_extrinsics': 'true'}.items())
    rviz = Node(
        package='rviz2', executable='rviz2', output='screen',
        arguments=['-d', PathJoinSubstitution([share, 'rviz', 'd435_mount.rviz'])])
    close = RegisterEventHandler(OnProcessExit(
        target_action=rviz, on_exit=[Shutdown(reason='D435 model viewer closed')]))
    return LaunchDescription([description, close, rviz])
