"""Shared recorder options for the public navigation launch entry points."""
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

DEFAULTS = {
    'record_experiment': ('false', 'Observe Nav2 goals and write experiment CSV/JSON logs'),
    'experiment_name': ('obstacle_avoidance', 'Experiment series name'),
    'scenario': ('default', 'Fixed obstacle layout / route identifier'),
    'log_dir': ('~/tetra_experiments', 'Root directory for uniquely named recording sessions'),
    'record_bag': ('true', 'Also record selected ROS topics with rosbag2'),
    'record_raw_depth': ('false', 'Include raw depth image/pointcloud in bag (larger recording)'),
}


def experiment_arguments():
    return [DeclareLaunchArgument(name, default_value=value, description=description)
            for name, (value, description) in DEFAULTS.items()]


def experiment_configurations():
    return {name: LaunchConfiguration(name) for name in DEFAULTS}
