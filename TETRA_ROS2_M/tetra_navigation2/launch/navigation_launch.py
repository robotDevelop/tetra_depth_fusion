# Copyright (c) 2018 Intel Corporation
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import copy
import os
import tempfile

import yaml

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, LogInfo, OpaqueFunction,
    RegisterEventHandler, SetEnvironmentVariable, SetLaunchConfiguration,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import LoadComposableNodes, SetParameter
from launch_ros.actions import Node
from launch_ros.descriptions import ComposableNode, ParameterFile
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml
from tetra_navigation2.experiment_launch import experiment_arguments


CONTROLLER_PLUGINS = {
    'dwb': ('dwb_core', 'dwb_core::DWBLocalPlanner'),
    'mppi': ('nav2_mppi_controller', 'nav2_mppi_controller::MPPIController'),
    'rpp': ('nav2_regulated_pure_pursuit_controller',
            'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController'),
}


def select_controller_parameters(parameters, selection, profiles_dir):
    """Replace only FollowPath; preserve the shared experiment configuration."""
    if selection not in (*CONTROLLER_PLUGINS, 'custom'):
        raise ValueError(f'Unknown local_planner: {selection}. Choose dwb, mppi, rpp or custom.')
    result = copy.deepcopy(parameters)
    if selection == 'custom':
        return result
    try:
        controller = result['controller_server']['ros__parameters']
    except (KeyError, TypeError) as error:
        raise ValueError('params_file needs controller_server.ros__parameters') from error
    if not isinstance(controller, dict):
        raise ValueError('controller_server.ros__parameters must be a mapping')
    if selection != 'dwb':
        with open(os.path.join(profiles_dir, selection + '.yaml'), encoding='utf-8') as stream:
            profile = yaml.safe_load(stream)
        if not isinstance(profile, dict) or set(profile) != {'FollowPath'}:
            raise ValueError('Controller profiles must contain only a FollowPath mapping')
        # Replace the entire subtree so DWB critics/parameters cannot leak into MPPI/RPP.
        controller['FollowPath'] = profile['FollowPath']
    plugin = controller.get('FollowPath', {})
    if not isinstance(plugin, dict) or plugin.get('plugin') != CONTROLLER_PLUGINS[selection][1]:
        raise ValueError(
            f'local_planner={selection} requires {CONTROLLER_PLUGINS[selection][1]}. '
            'Use local_planner:=custom to keep a different plugin from params_file.')
    # The existing behavior trees refer to controller_id="FollowPath".
    controller['controller_plugins'] = ['FollowPath']
    return result


def configure_local_planner(context):
    selection = LaunchConfiguration('local_planner').perform(context)
    source = LaunchConfiguration('params_file').perform(context)
    if selection == 'custom':
        return [SetLaunchConfiguration('selected_nav2_params', source),
                LogInfo(msg=f'local_planner=custom; using controller settings from {source}')]
    package, plugin = CONTROLLER_PLUGINS[selection]
    # Fail with an actionable error before starting navigation if a plugin is missing.
    get_package_share_directory(package)
    with open(source, encoding='utf-8') as stream:
        parameters = yaml.safe_load(stream)
    profiles_dir = os.path.join(get_package_share_directory('tetra_navigation2'), 'params', 'controllers')
    parameters = select_controller_parameters(parameters, selection, profiles_dir)
    with tempfile.NamedTemporaryFile(
            mode='w', prefix=f'tetra_nav2_{selection}_', suffix='.yaml',
            encoding='utf-8', delete=False) as stream:
        yaml.safe_dump(parameters, stream, sort_keys=False)
        selected_file = stream.name

    def cleanup(_context):
        if os.path.exists(selected_file):
            os.unlink(selected_file)

    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        SetLaunchConfiguration('selected_nav2_params', selected_file),
        LogInfo(msg=f'local_planner={selection}; FollowPath.plugin={plugin}; params={selected_file}'),
    ]


def generate_launch_description():
    # Get the launch directory
    bringup_dir = get_package_share_directory('tetra_navigation2')

    namespace = LaunchConfiguration('namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    params_file = LaunchConfiguration('selected_nav2_params')
    use_composition = LaunchConfiguration('use_composition')
    container_name = LaunchConfiguration('container_name')
    container_name_full = (namespace, '/', container_name)
    use_respawn = LaunchConfiguration('use_respawn')
    log_level = LaunchConfiguration('log_level')

    lifecycle_nodes = [
        'controller_server',
        'smoother_server',
        'planner_server',
        'behavior_server',
        'velocity_smoother',
        'collision_monitor',
        'bt_navigator',
        'waypoint_follower',
    ]

    # Map fully qualified names to relative ones so the node's namespace can be prepended.
    # In case of the transforms (tf), currently, there doesn't seem to be a better alternative
    # https://github.com/ros/geometry2/issues/32
    # https://github.com/ros/robot_state_publisher/pull/30
    # TODO(orduno) Substitute with `PushNodeRemapping`
    #              https://github.com/ros2/launch_ros/issues/56
    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    # Create our own temporary YAML files that include substitutions
    param_substitutions = {
        'autostart': autostart,
        'use_sim_time': use_sim_time,
        'default_nav_to_pose_bt_xml': os.path.join(
            bringup_dir, 'behavior_trees', 'navigate_to_pose_w_replanning_and_recovery.xml'),
        'default_nav_through_poses_bt_xml': os.path.join(
            bringup_dir, 'behavior_trees', 'navigate_through_poses_w_replanning_and_recovery.xml'),
    }

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites=param_substitutions,
            convert_types=True,
        ),
        allow_substs=True,
    )

    stdout_linebuf_envvar = SetEnvironmentVariable(
        'RCUTILS_LOGGING_BUFFERED_STREAM', '1'
    )

    declare_namespace_cmd = DeclareLaunchArgument(
        'namespace', default_value='', description='Top-level namespace'
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation (Gazebo) clock if true',
    )

    declare_params_file_cmd = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(bringup_dir, 'params', 'navigation.yaml'),
        description='Full path to the ROS2 parameters file to use for all launched nodes',
    )

    declare_autostart_cmd = DeclareLaunchArgument(
        'autostart',
        default_value='true',
        description='Automatically startup the nav2 stack',
    )

    declare_use_composition_cmd = DeclareLaunchArgument(
        'use_composition',
        default_value='False',
        description='Use composed bringup if True',
    )

    declare_container_name_cmd = DeclareLaunchArgument(
        'container_name',
        default_value='nav2_container',
        description='the name of conatiner that nodes will load in if use composition',
    )

    declare_use_respawn_cmd = DeclareLaunchArgument(
        'use_respawn',
        default_value='False',
        description='Whether to respawn if a node crashes. Applied when composition is disabled.',
    )

    declare_log_level_cmd = DeclareLaunchArgument(
        'log_level', default_value='info', description='log level'
    )

    load_nodes = GroupAction(
        condition=UnlessCondition(use_composition),
        actions=[
            SetParameter('use_sim_time', use_sim_time),
            Node(
                package='nav2_controller',
                executable='controller_server',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings + [('cmd_vel', 'cmd_vel_raw')],
            ),
            Node(
                package='nav2_smoother',
                executable='smoother_server',
                name='smoother_server',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings,
            ),
            Node(
                package='nav2_planner',
                executable='planner_server',
                name='planner_server',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings,
            ),
            Node(
                package='nav2_behaviors',
                executable='behavior_server',
                name='behavior_server',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings + [('cmd_vel', 'cmd_vel_raw')],
            ),
            Node(
                package='nav2_bt_navigator',
                executable='bt_navigator',
                name='bt_navigator',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings,
            ),
            Node(
                package='nav2_waypoint_follower',
                executable='waypoint_follower',
                name='waypoint_follower',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings,
            ),
            Node(
                package='nav2_velocity_smoother',
                executable='velocity_smoother',
                name='velocity_smoother',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings
                + [('cmd_vel', 'cmd_vel_raw')],
            ),
            Node(
                package='nav2_collision_monitor',
                executable='collision_monitor',
                name='collision_monitor',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=['--ros-args', '--log-level', log_level],
                remappings=remappings,
            ),
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_navigation',
                output='screen',
                arguments=['--ros-args', '--log-level', log_level],
                parameters=[{'autostart': autostart}, {'node_names': lifecycle_nodes}],
            ),
        ],
    )

    load_composable_nodes = GroupAction(
        condition=IfCondition(use_composition),
        actions=[
            SetParameter('use_sim_time', use_sim_time),
            LoadComposableNodes(
                target_container=container_name_full,
                composable_node_descriptions=[
                    ComposableNode(
                        package='nav2_controller',
                        plugin='nav2_controller::ControllerServer',
                        name='controller_server',
                        parameters=[configured_params],
                        remappings=remappings + [('cmd_vel', 'cmd_vel_raw')],
                    ),
                    ComposableNode(
                        package='nav2_smoother',
                        plugin='nav2_smoother::SmootherServer',
                        name='smoother_server',
                        parameters=[configured_params],
                        remappings=remappings,
                    ),
                    ComposableNode(
                        package='nav2_planner',
                        plugin='nav2_planner::PlannerServer',
                        name='planner_server',
                        parameters=[configured_params],
                        remappings=remappings,
                    ),
                    ComposableNode(
                        package='nav2_behaviors',
                        plugin='behavior_server::BehaviorServer',
                        name='behavior_server',
                        parameters=[configured_params],
                        remappings=remappings + [('cmd_vel', 'cmd_vel_raw')],
                    ),
                    ComposableNode(
                        package='nav2_bt_navigator',
                        plugin='nav2_bt_navigator::BtNavigator',
                        name='bt_navigator',
                        parameters=[configured_params],
                        remappings=remappings,
                    ),
                    ComposableNode(
                        package='nav2_waypoint_follower',
                        plugin='nav2_waypoint_follower::WaypointFollower',
                        name='waypoint_follower',
                        parameters=[configured_params],
                        remappings=remappings,
                    ),
                    ComposableNode(
                        package='nav2_velocity_smoother',
                        plugin='nav2_velocity_smoother::VelocitySmoother',
                        name='velocity_smoother',
                        parameters=[configured_params],
                        remappings=remappings
                        + [('cmd_vel', 'cmd_vel_raw')],
                    ),
                    ComposableNode(
                        package='nav2_collision_monitor',
                        plugin='nav2_collision_monitor::CollisionMonitor',
                        name='collision_monitor',
                        parameters=[configured_params],
                        remappings=remappings,
                    ),
                    ComposableNode(
                        package='nav2_lifecycle_manager',
                        plugin='nav2_lifecycle_manager::LifecycleManager',
                        name='lifecycle_manager_navigation',
                        parameters=[
                            {'autostart': autostart, 'node_names': lifecycle_nodes}
                        ],
                    ),
                ],
            ),
        ],
    )

    # Create the launch description and populate
    ld = LaunchDescription()

    # Set environment variables
    ld.add_action(stdout_linebuf_envvar)

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_use_composition_cmd)
    ld.add_action(declare_container_name_cmd)
    ld.add_action(declare_use_respawn_cmd)
    ld.add_action(declare_log_level_cmd)
    ld.add_action(DeclareLaunchArgument(
        'local_planner', default_value='dwb', choices=['dwb', 'mppi', 'rpp', 'custom'],
        description='Controller algorithm; custom keeps params_file controllers'))
    for argument in experiment_arguments():
        ld.add_action(argument)
    ld.add_action(OpaqueFunction(function=configure_local_planner))
    ld.add_action(Node(
        package='tetra_navigation2', executable='experiment_logger', name='experiment_logger',
        condition=IfCondition(LaunchConfiguration('record_experiment')), output='screen',
        sigterm_timeout='15', sigkill_timeout='5',
        additional_env={'OPENBLAS_NUM_THREADS': '1'},
        parameters=[configured_params, {
            'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
            'local_planner': ParameterValue(LaunchConfiguration('local_planner'), value_type=str),
            'config_file': ParameterValue(params_file, value_type=str),
            **{name: ParameterValue(LaunchConfiguration(name), value_type=str)
               for name in ('log_dir', 'experiment_name', 'scenario')},
            **{name: ParameterValue(LaunchConfiguration(name), value_type=bool)
               for name in ('record_bag', 'record_raw_depth')},
        }], remappings=remappings))
    # One preprocessor is shared by global/local depth layers in both launch modes.
    ld.add_action(Node(
        package='tetra_navigation2', executable='depth_obstacle_filter',
        name='depth_obstacle_filter', output='screen', parameters=[configured_params],
        remappings=remappings))
    # Add the actions to launch all of the navigation nodes
    ld.add_action(load_nodes)
    ld.add_action(load_composable_nodes)

    return ld
