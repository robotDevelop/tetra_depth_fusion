"""Passive Nav2 observer: never sends a goal, velocity, or motor command."""
import copy
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time
import uuid

import numpy as np
import psutil
import rclpy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose, NavigateThroughPoses
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from rcl_interfaces.msg import ParameterEvent
from rcl_interfaces.srv import GetParameters, ListParameters
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import parameter_value_to_python
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import Int32, String
from tf2_ros import Buffer, TransformListener
import yaml

from .experiment_io import RunFiles, digest, safe_name, utc_now, write_csv, write_json
from .experiment_metrics import MotionMetrics, Samples, path_length, point_path_distance, point_polygon_distances


TERMINAL = {4: 'succeeded', 5: 'canceled', 6: 'aborted'}
PARAMETER_NODES = ('controller_server', 'planner_server', 'local_costmap/local_costmap',
                   'global_costmap/global_costmap', 'velocity_smoother',
                   'collision_monitor', 'depth_obstacle_filter')
TOPICS = {
    'odom': '/odom', 'scan': '/scan', 'depth': '/camera1/depth/obstacle_points',
    'costmap': 'local_costmap/costmap', 'plan': 'plan', 'map': '/map',
    'raw_cmd': 'cmd_vel_raw', 'final_cmd': 'cmd_vel_nav2',
    'bumper': '/bumper_data', 'emg': '/emg_state',
}


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def rotation_matrix(q):
    norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
    if norm < 1e-12:
        raise ValueError('Invalid zero TF quaternion')
    x, y, z, w = np.array([q.x, q.y, q.z, q.w]) / math.sqrt(norm)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def cloud_xyz(msg):
    if not msg.width or not msg.height:
        return np.empty((0, 3))
    fields = {f.name: f for f in msg.fields}
    if any(k not in fields or fields[k].datatype != 7 for k in ('x', 'y', 'z')):
        raise ValueError('Expected FLOAT32 XYZ fields')
    dtype = np.dtype({'names': ['x', 'y', 'z'], 'formats': [('>' if msg.is_bigendian else '<')+'f4']*3,
                     'offsets': [fields[k].offset for k in ('x', 'y', 'z')], 'itemsize': msg.point_step})
    data = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=msg.data,
                      strides=(msg.row_step, msg.point_step))
    xyz = np.column_stack([data[k].ravel() for k in ('x', 'y', 'z')])
    return xyz[np.isfinite(xyz).all(axis=1)]


class ExperimentLogger(Node):
    def __init__(self):
        super().__init__('experiment_logger')
        defaults = {
            'log_dir': '~/tetra_experiments', 'experiment_name': 'obstacle_avoidance',
            'scenario': 'default', 'local_planner': 'unknown', 'config_file': '',
            'record_bag': True, 'record_raw_depth': False,
            'data_kind': 'simulation' if self.get_parameter('use_sim_time').value else 'real',
            'sample_rate': 10.0, 'max_sensor_age': 0.5, 'max_odom_gap': 0.5,
            'max_plausible_speed': 1.5, 'velocity_filter_cutoff_hz': 3.0,
            'stop_speed': 0.02, 'stop_yaw_rate': 0.05, 'min_stop_duration': 1.0,
            'base_frame': 'base_footprint', 'bumper_active_mask': 0, 'bumper_active_high': True,
            'min_free_disk_mb': 512.0,
            'footprint': '[[0.240,0.260],[-0.490,0.260],[-0.490,-0.260],[0.240,-0.260]]',
        }
        self.options = {k: self.declare_parameter(k, v).value for k, v in defaults.items()}
        if any(self.options[k] <= 0 for k in ('sample_rate', 'max_sensor_age', 'max_odom_gap',
                                             'max_plausible_speed', 'velocity_filter_cutoff_hz')):
            raise ValueError('Sampling, freshness and motion limits must be positive')
        self.footprint = np.array(json.loads(self.options['footprint']), dtype=float)
        point_polygon_distances([], self.footprint)
        self.started_ros = self.now()
        self.started_wall = time.monotonic()
        name = safe_name(self.options['experiment_name'])
        token = time.strftime('%Y%m%dT%H%M%S', time.gmtime()) + '_' + uuid.uuid4().hex[:8]
        self.directory = Path(self.options['log_dir']).expanduser() / name / (token + '_' + safe_name(self.options['local_planner']))
        self.directory.mkdir(parents=True, exist_ok=False)
        self.session_events = (self.directory / 'events.jsonl').open('w', encoding='utf-8')
        self.config = {}
        if self.options['config_file']:
            self.config = yaml.safe_load(Path(self.options['config_file']).read_text()) or {}
            (self.directory / 'launch_parameters.yaml').write_text(yaml.safe_dump(self.config, sort_keys=False))
            configured_footprint = self.config.get('local_costmap', {}).get('local_costmap', {}).get('ros__parameters', {}).get('footprint')
            if configured_footprint:
                self.footprint = np.array(json.loads(configured_footprint), dtype=float)
        common = copy.deepcopy(self.config)
        common.get('controller_server', {}).get('ros__parameters', {}).pop('FollowPath', None)
        self.common_hash = digest(common) if common else None
        self.config_hash = digest(self.config) if self.config else None
        repo = Path(__file__).resolve().parents[2]
        def git(*args):
            try:
                return subprocess.check_output(['git', '-C', str(repo), *args], stderr=subprocess.DEVNULL, text=True).strip()
            except (OSError, subprocess.CalledProcessError):
                return None
        self.session = {
            'schema_version': 1, 'created_utc': utc_now(), 'session_id': self.directory.name,
            'options': self.options, 'ros_domain_id': os.environ.get('ROS_DOMAIN_ID', '0'),
            'use_sim_time': self.get_parameter('use_sim_time').value,
            'git_commit': git('rev-parse', 'HEAD'), 'git_dirty': bool(git('status', '--porcelain')),
            'config_sha256': self.config_hash, 'common_config_sha256': self.common_hash,
            'footprint_xy_m': self.footprint.tolist(),
        }
        write_json(self.directory / 'session.json', self.session)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.runs, self.closed_goals, self.completed = {}, set(), []
        self.cache, self.parameter_snapshots, self.pending_parameters = {}, {}, set()
        self.pending_observations = {}
        self.parameter_clients = {name: (self.create_client(ListParameters, name+'/list_parameters'),
                               self.create_client(GetParameters, name+'/get_parameters'))
                        for name in PARAMETER_NODES}
        self.map_hash = self.map_metadata = None
        self.last_depth_process = -math.inf
        self.last_now = self.now()
        self.sequence = 0
        self.bag = self.bag_log = None
        self.bag_checked = False
        self.cpu_process = psutil.Process()
        self.cpu_process.cpu_percent()
        psutil.cpu_percent()
        self.controller_process = None
        self.controller_scope = None
        self.resource_values = {}
        self.closed = False
        self.subscriptions_owned = []
        sensor = qos_profile_sensor_data
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        def sub(msg_type, topic, callback, qos=sensor):
            self.subscriptions_owned.append(self.create_subscription(msg_type, topic, callback, qos))
        sub(Odometry, TOPICS['odom'], self.odom)
        sub(LaserScan, TOPICS['scan'], self.scan)
        sub(PointCloud2, TOPICS['depth'], self.depth)
        sub(OccupancyGrid, TOPICS['costmap'], self.costmap, latched)
        sub(OccupancyGrid, TOPICS['map'], self.map, latched)
        sub(NavPath, TOPICS['plan'], self.plan)
        sub(Twist, TOPICS['raw_cmd'], lambda msg: self.command(msg, 'raw_cmd'))
        sub(Twist, TOPICS['final_cmd'], lambda msg: self.command(msg, 'final_cmd'))
        sub(Int32, TOPICS['bumper'], lambda msg: self.hardware(msg, 'bumper'))
        sub(Int32, TOPICS['emg'], lambda msg: self.hardware(msg, 'emg'))
        sub(String, 'experiment/events', self.annotation, 10)
        sub(ParameterEvent, '/parameter_events', self.parameter_event, 100)
        for name, action in (('navigate_to_pose', NavigateToPose), ('navigate_through_poses', NavigateThroughPoses)):
            sub(GoalStatusArray, name+'/_action/status', lambda msg, n=name: self.status(msg, n), latched)
            sub(action.Impl.FeedbackMessage, name+'/_action/feedback', lambda msg, n=name: self.feedback(msg, n))
        self.create_timer(1 / self.options['sample_rate'], self.sample)
        self.create_timer(1.0, self.housekeeping)
        self.create_timer(3.0, self.snapshot_parameters)
        if self.options['record_bag']:
            self.start_bag()
        self.get_logger().info(f'Experiment logs: {self.directory}; waiting for a Nav2 goal')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def event(self, kind, **details):
        event = dict(ros_time_s=self.now(), utc=utc_now(), kind=kind, **details)
        self.session_events.write(json.dumps(event, ensure_ascii=False, allow_nan=False) + '\n')
        self.session_events.flush()
        for run in self.runs.values():
            run['files'].event(event)

    def transform(self, points, source, stamp, target=None):
        target = target or self.options['base_frame']
        if target == source:
            return np.asarray(points)
        tf = self.buffer.lookup_transform(target, source, Time.from_msg(stamp), timeout=Duration(seconds=0)).transform
        return np.asarray(points) @ rotation_matrix(tf.rotation).T + [tf.translation.x, tf.translation.y, tf.translation.z]

    def start_run(self, key, action, goal_stamp, partial=False):
        self.sequence += 1
        now = self.now()
        partial |= goal_stamp is None or goal_stamp < self.started_ros - 0.1 or now - goal_stamp > 0.5
        metadata = dict(
            self.session, run_id=key, action=action, run_number=self.sequence,
            scenario=self.options['scenario'], local_planner=self.options['local_planner'],
            goal_accepted_ros_s=goal_stamp, observed_start_ros_s=now, started_utc=utc_now(),
            partial_start=partial, map_sha256=self.map_hash, map_metadata=self.map_metadata,
            parameter_snapshots_at_start=copy.deepcopy(self.parameter_snapshots))
        folder = self.directory / f'run_{self.sequence:03d}_{key[:8]}'
        run = dict(metadata=metadata, files=RunFiles(folder, metadata),
                   motion=MotionMetrics(self.options['max_odom_gap'], self.options['max_plausible_speed'],
                                        self.options['velocity_filter_cutoff_hz'], self.options['stop_speed'],
                                        self.options['stop_yaw_rate'], self.options['min_stop_duration']),
                   stats={k: Samples() for k in ('lidar', 'depth', 'costmap', 'path_error', 'cmd_interval',
                                                 'host_cpu', 'controller_cpu', 'controller_rss', 'logger_cpu', 'depth_age')},
                   rows=0, fresh={k: 0 for k in ('lidar', 'depth', 'costmap')},
                   plan_updates=0, initial_plan_length=None, recoveries=None, remaining=None,
                   bumper_samples=0, bumper_episodes=0, last_contact=None,
                   config_changed=False, overlap=bool(self.runs), last_cmd_wall=None)
        for other in self.runs.values():
            other['overlap'] = True
        self.runs[key] = run
        self.event('goal_started', run_id=key, action=action, partial_start=partial)
        self.snapshot_parameters(force=True)
        self.get_logger().info(f'Run {self.sequence}: {key}; {self.options["local_planner"]}')

    def status(self, msg, action):
        for entry in sorted(msg.status_list, key=lambda value: stamp_s(value.goal_info.stamp)):
            key = bytes(entry.goal_info.goal_id.uuid).hex()
            if key in self.closed_goals:
                continue
            if entry.status in (1, 2, 3) and key not in self.runs:
                self.start_run(key, action, stamp_s(entry.goal_info.stamp))
            if entry.status in TERMINAL and key in self.runs:
                self.finish_run(key, TERMINAL[entry.status])

    def feedback(self, msg, action):
        key = bytes(msg.goal_id.uuid).hex()
        if key not in self.runs or key in self.closed_goals:
            return
        run = self.runs[key]
        run['recoveries'] = max(run['recoveries'] or 0, msg.feedback.number_of_recoveries)
        run['remaining'] = float(msg.feedback.distance_remaining)

    def odom(self, msg):
        now, stamp = self.now(), stamp_s(msg.header.stamp)
        self.cache['odom'] = (stamp, msg)
        if not -0.1 <= now - stamp <= self.options['max_odom_gap']:
            return
        p, q, v = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        for run in self.runs.values():
            if stamp >= run['metadata']['observed_start_ros_s'] - 0.02:
                run['motion'].update(stamp, p.x, p.y, yaw, v.linear.x, v.linear.y, v.angular.z)

    def observe_points(self, kind, points, header, cell_radius=0.0):
        try:
            points = self.transform(points, header.frame_id, header.stamp)
            distances = point_polygon_distances(points[:, :2], self.footprint)
            clearance = max(0.0, float(distances.min()) - cell_radius) if len(distances) else None
            self.cache[kind] = (stamp_s(header.stamp), clearance)
            self.pending_observations.pop(kind, None)
        except Exception as error:
            # A failed TF/parse is missing data, never zero clearance or empty space.
            # DDS can deliver a cloud/costmap before the TF with the same stamp.
            # Retry it on the sampling timer, without substituting a latest-time TF.
            self.pending_observations[kind] = (points, header, cell_radius)
            self.get_logger().warning(f'{kind} metric unavailable: {error}', throttle_duration_sec=5.0)

    def scan(self, msg):
        ranges = np.array(msg.ranges, dtype=float)
        valid = np.isfinite(ranges) & (ranges >= msg.range_min) & (ranges <= msg.range_max)
        angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment
        points = np.column_stack((ranges[valid]*np.cos(angles[valid]), ranges[valid]*np.sin(angles[valid]), np.zeros(valid.sum())))
        self.observe_points('lidar', points, msg.header)

    def depth(self, msg):
        if time.monotonic() - self.last_depth_process < 0.19:
            return
        self.last_depth_process = time.monotonic()
        try:
            self.observe_points('depth', cloud_xyz(msg), msg.header)
        except (ValueError, BufferError) as error:
            self.cache.pop('depth', None)
            self.get_logger().warning(str(error), throttle_duration_sec=5.0)

    def costmap(self, msg):
        data = np.asarray(msg.data, dtype=np.int8)
        occupied = np.flatnonzero(data == 100)  # Lethal only, not inflation or unknown cells.
        width, resolution, origin = msg.info.width, msg.info.resolution, msg.info.origin
        if width == 0:
            return
        points = np.column_stack(((occupied % width + 0.5)*resolution,
                                  (occupied // width + 0.5)*resolution, np.zeros(len(occupied))))
        points = points @ rotation_matrix(origin.orientation).T + [origin.position.x, origin.position.y, origin.position.z]
        self.observe_points('costmap', points, msg.header, resolution/math.sqrt(2))

    def map(self, msg):
        info = dict(frame=msg.header.frame_id, resolution=msg.info.resolution, width=msg.info.width,
                    height=msg.info.height, origin=[msg.info.origin.position.x, msg.info.origin.position.y,
                                                  msg.info.origin.orientation.z, msg.info.origin.orientation.w])
        self.map_hash = hashlib.sha256(json.dumps(info, sort_keys=True).encode() + bytes(np.asarray(msg.data, dtype=np.int8))).hexdigest()
        self.map_metadata = info

    def plan(self, msg):
        points = np.array([[p.pose.position.x, p.pose.position.y] for p in msg.poses], dtype=float).reshape(-1, 2)
        self.cache['plan'] = (stamp_s(msg.header.stamp), (msg, points))
        length = path_length(points)
        for run in self.runs.values():
            if stamp_s(msg.header.stamp) >= run['metadata']['observed_start_ros_s'] - 0.1:
                run['plan_updates'] += 1
                if run['initial_plan_length'] is None:
                    run['initial_plan_length'] = length

    def command(self, msg, key):
        self.cache[key] = (self.now(), (msg.linear.x, msg.angular.z))
        if key == 'raw_cmd':
            now = time.monotonic()
            for run in self.runs.values():
                if run['last_cmd_wall'] is not None:
                    run['stats']['cmd_interval'].add(now - run['last_cmd_wall'])
                run['last_cmd_wall'] = now

    def hardware(self, msg, key):
        self.cache[key] = (self.now(), msg.data)
        if key != 'bumper':
            return
        mask = self.options['bumper_active_mask']
        for run in self.runs.values():
            run['bumper_samples'] += 1
            if mask:
                contact = bool((msg.data if self.options['bumper_active_high'] else ~msg.data) & mask)
                if contact and not run['last_contact']:
                    run['bumper_episodes'] += 1
                run['last_contact'] = contact

    def annotation(self, msg):
        self.event('operator_annotation', text=msg.data)

    def parameter_event(self, msg):
        monitored = {self.get_namespace().rstrip('/') + '/' + n for n in PARAMETER_NODES}
        if msg.node in monitored and (msg.changed_parameters or msg.deleted_parameters):
            for run in self.runs.values():
                run['config_changed'] = True
            self.event('parameter_changed', node=msg.node,
                       names=[p.name for p in [*msg.changed_parameters, *msg.deleted_parameters]])

    def sample(self):
        now = self.now()
        if now < self.last_now - 0.01:
            for key in list(self.runs):
                self.finish_run(key, 'clock_reset')
            self.cache.clear()
            self.pending_observations.clear()
        self.last_now = now
        for kind, (points, header, radius) in list(self.pending_observations.items()):
            if now - stamp_s(header.stamp) <= self.options['max_sensor_age']:
                self.observe_points(kind, points, header, radius)
            else:
                self.pending_observations.pop(kind, None)
        if not self.runs:
            return
        common = dict(ros_time_s=now)
        for kind in ('lidar', 'depth', 'costmap'):
            cached = self.cache.get(kind)
            age = now - cached[0] if cached else None
            common[kind+'_age_s'] = age
            common[kind+'_clearance_m'] = cached[1] if age is not None and -0.1 <= age <= self.options['max_sensor_age'] else None
        for key, prefix in (('raw_cmd', 'cmd_raw'), ('final_cmd', 'cmd_final')):
            cached = self.cache.get(key)
            if cached and -0.1 <= now-cached[0] <= self.options['max_sensor_age']:
                common[prefix+'_vx_mps'], common[prefix+'_wz_radps'] = cached[1]
        for kind in ('bumper', 'emg'):
            cached = self.cache.get(kind)
            common[kind+'_raw'] = cached[1] if cached and 0 <= now-cached[0] <= 0.5 else None
        odom = self.cache.get('odom')
        common['odom_age_s'] = now - odom[0] if odom else None
        common['path_error_m'] = None
        plan = self.cache.get('plan')
        if odom and plan and -0.1 <= now-odom[0] <= self.options['max_odom_gap'] and 0 <= now-plan[0] <= 2.0:
            msg = odom[1]
            p = msg.pose.pose.position
            try:
                point = self.transform([[p.x, p.y, p.z]], msg.header.frame_id, msg.header.stamp, plan[1][0].header.frame_id)
                common['path_error_m'] = point_path_distance(point[0, :2], plan[1][1])
            except Exception:
                pass
        common.update(self.resource_values)
        for run in self.runs.values():
            row = dict(common, elapsed_s=now-run['metadata']['observed_start_ros_s'],
                       distance_remaining_m=run['remaining'], nav2_recoveries=run['recoveries'])
            if odom and -0.1 <= now-odom[0] <= self.options['max_odom_gap']:
                row.update(run['motion'].latest)
            run['files'].row(row)
            run['rows'] += 1
            for kind in ('lidar', 'depth', 'costmap'):
                age = common[kind+'_age_s']
                run['fresh'][kind] += int(age is not None and -0.1 <= age <= self.options['max_sensor_age'])
                run['stats'][kind].add(common[kind+'_clearance_m'])
            run['stats']['path_error'].add(common['path_error_m'])
            run['stats']['depth_age'].add(common['depth_age_s'])
            for key, column in (('host_cpu', 'host_cpu_percent'), ('controller_cpu', 'controller_cpu_percent'),
                                ('controller_rss', 'controller_rss_mb'), ('logger_cpu', 'logger_cpu_percent')):
                run['stats'][key].add(common.get(column))

    def finish_run(self, key, outcome):
        run = self.runs[key]
        now, metadata = self.now(), run['metadata']
        observed = max(0.0, now - metadata['observed_start_ros_s'])
        goal_start = metadata['goal_accepted_ros_s']
        motion = run['motion'].summary(observed)
        reasons = []
        if metadata['partial_start']:
            reasons.append('partial_start')
        if run['overlap']:
            reasons.append('overlapping_goals')
        if run['config_changed']:
            reasons.append('parameters_changed')
        if outcome not in TERMINAL.values():
            reasons.append(outcome)
        plugin = self.parameter_snapshots.get('controller_server', {}).get('FollowPath.plugin')
        if not plugin:
            plugin = self.config.get('controller_server', {}).get('ros__parameters', {}).get('FollowPath', {}).get('plugin')
        summary = dict(
            schema_version=1, data_kind=self.options['data_kind'], session_id=self.directory.name,
            use_sim_time=self.session['use_sim_time'],
            record_bag=self.options['record_bag'], record_raw_depth=self.options['record_raw_depth'],
            sample_rate_hz=self.options['sample_rate'],
            run_id=key, run_number=metadata['run_number'], experiment=self.options['experiment_name'],
            scenario=self.options['scenario'], local_planner=self.options['local_planner'],
            controller_plugin=plugin, outcome=outcome, started_utc=metadata['started_utc'], finished_utc=utc_now(),
            duration_s=max(0.0, now-goal_start) if goal_start is not None else None,
            observed_duration_s=observed, trial_complete=not reasons,
            exclusion_reason=';'.join(reasons),
            config_sha256=self.config_hash, common_config_sha256=self.common_hash,
            map_sha256=metadata['map_sha256'], map_end_sha256=self.map_hash,
            initial_plan_length_m=run['initial_plan_length'], global_plan_updates=run['plan_updates'],
            nav2_reported_recoveries=run['recoveries'], final_distance_remaining_m=run['remaining'],
            bumper_samples=run['bumper_samples'],
            bumper_active_episodes=run['bumper_episodes'] if run['bumper_samples'] and self.options['bumper_active_mask'] else None,
            physical_collision_count=None, controller_cpu_scope=self.controller_scope,
            **motion)
        summary['path_length_ratio'] = (motion['path_length_m'] / run['initial_plan_length']
                                        if motion['path_length_m'] is not None and run['initial_plan_length'] else None)
        for kind in ('lidar', 'depth', 'costmap'):
            summary[kind+'_clearance_min_m'] = run['stats'][kind].minimum
            summary[kind+'_fresh_ratio'] = run['fresh'][kind] / run['rows'] if run['rows'] else None
        summary.update(path_error_rms_m=run['stats']['path_error'].rms(),
                       path_error_samples=run['stats']['path_error'].n,
                       cmd_interval_mean_s=run['stats']['cmd_interval'].mean(),
                       cmd_interval_max_s=run['stats']['cmd_interval'].maximum,
                       depth_age_mean_s=run['stats']['depth_age'].mean())
        for metric in ('host_cpu', 'controller_cpu', 'logger_cpu'):
            summary[metric+'_mean_percent'] = run['stats'][metric].mean()
        summary['controller_rss_max_mb'] = run['stats']['controller_rss'].maximum
        self.event('goal_finished', run_id=key, outcome=outcome)
        write_json(run['files'].directory / 'parameters_at_finish.json', self.parameter_snapshots)
        run['files'].finish(summary)
        self.completed.append(summary)
        write_csv(self.directory / 'summary.csv', self.completed)
        self.closed_goals.add(key)
        del self.runs[key]
        message = f'Run saved: {run["files"].directory} ({outcome})'
        if self.context.ok():
            self.get_logger().info(message)
        else:
            print(message, flush=True)

    def snapshot_parameters(self, force=False):
        for name, (list_client, get_client) in self.parameter_clients.items():
            if name in self.pending_parameters or (not force and name in self.parameter_snapshots) or not (list_client.service_is_ready() and get_client.service_is_ready()):
                continue
            self.pending_parameters.add(name)
            future = list_client.call_async(ListParameters.Request(prefixes=[], depth=0))
            def listed(done, name=name, get_client=get_client):
                try:
                    names = done.result().result.names
                    request = get_client.call_async(GetParameters.Request(names=names))
                    def got(result, name=name, names=names):
                        try:
                            self.parameter_snapshots[name] = dict(zip(names, [parameter_value_to_python(v) for v in result.result().values]))
                            write_json(self.directory / 'parameter_snapshots.json', self.parameter_snapshots)
                        except Exception as error:
                            self.get_logger().warning(f'Parameter snapshot {name}: {error}')
                        finally:
                            self.pending_parameters.discard(name)
                    request.add_done_callback(got)
                except Exception:
                    self.pending_parameters.discard(name)
            future.add_done_callback(listed)

    def start_bag(self):
        topics = list(TOPICS.values()) + ['/tf', '/tf_static', '/clock', '/rosout', '/parameter_events',
            'cmd_vel_smoothed', 'global_costmap/costmap', '/camera1/depth/clearing_points',
            '/camera1/depth/ground_plane', 'experiment/events']
        for name in ('navigate_to_pose', 'navigate_through_poses'):
            topics += [name+'/_action/status', name+'/_action/feedback']
        if self.options['record_raw_depth']:
            topics += ['/camera1/depth/color/points', '/camera1/depth/image_rect_raw']
        topics = sorted({self.resolve_topic_name(topic) for topic in topics})
        # Explicit reliable/transient-local profiles preserve latched map and static TF.
        overrides = {self.resolve_topic_name(topic): dict(history='keep_last', depth=10,
                     reliability='reliable', durability='transient_local')
                     for topic in ('/tf_static', '/map', 'local_costmap/costmap', 'global_costmap/costmap')}
        qos_file = self.directory / 'bag_qos.yaml'
        qos_file.write_text(yaml.safe_dump(overrides))
        command = ['ros2', 'bag', 'record', '--include-hidden-topics', '--max-bag-size', '536870912',
                   '--max-cache-size', '33554432', '--qos-profile-overrides-path', str(qos_file),
                   '-o', str(self.directory / 'rosbag2')]
        if self.get_parameter('use_sim_time').value:
            command.append('--use-sim-time')
        self.bag_log = (self.directory / 'rosbag_record.log').open('w')
        self.bag = subprocess.Popen(command + topics, stdout=self.bag_log, stderr=subprocess.STDOUT,
                                    stdin=subprocess.DEVNULL, start_new_session=True)
        self.event('bag_started', pid=self.bag.pid, topics=topics)

    def stop_bag(self):
        if self.bag and self.bag.poll() is None:
            # Only this child process group; never signal the user's bringup.
            os.killpg(self.bag.pid, signal.SIGINT)
            try:
                self.bag.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(self.bag.pid, signal.SIGTERM)
                self.bag.wait(timeout=4)
        if self.bag_log:
            self.bag_log.close()
            self.bag_log = None

    def housekeeping(self):
        for run in self.runs.values():
            run['files'].flush()
        if self.bag and self.bag.poll() is not None and not self.bag_checked:
            self.bag_checked = True
            self.event('bag_exited', returncode=self.bag.returncode)
            self.get_logger().warning('rosbag recorder stopped; inspect rosbag_record.log')
        if self.bag and self.bag.poll() is None and shutil.disk_usage(self.directory).free / 2**20 < self.options['min_free_disk_mb']:
            self.stop_bag()
            self.event('bag_stopped_low_disk')
        try:
            if self.controller_process is None or not self.controller_process.is_running():
                self.controller_process = None
                domain = os.environ.get('ROS_DOMAIN_ID', '0')
                for proc in psutil.process_iter(['cmdline']):
                    args = proc.info['cmdline'] or []
                    if not args or Path(args[0]).name not in ('controller_server', 'component_container_isolated'):
                        continue
                    try:
                        if proc.environ().get('ROS_DOMAIN_ID', '0') == domain:
                            self.controller_process = proc
                            self.controller_scope = 'controller_server' if Path(args[0]).name == 'controller_server' else 'nav2_container'
                            proc.cpu_percent()
                            break
                    except (psutil.AccessDenied, psutil.NoSuchProcess):
                        continue
            self.resource_values = dict(host_cpu_percent=psutil.cpu_percent(), logger_cpu_percent=self.cpu_process.cpu_percent())
            if self.controller_process:
                self.resource_values.update(controller_cpu_percent=self.controller_process.cpu_percent(),
                                            controller_rss_mb=self.controller_process.memory_info().rss / 2**20)
        except (psutil.AccessDenied, psutil.NoSuchProcess):
            self.controller_process = None

    def close(self):
        if self.closed:
            return
        self.closed = True
        for key in list(self.runs):
            self.finish_run(key, 'interrupted')
        self.stop_bag()
        self.session['closed_utc'] = utc_now()
        self.session['completed_runs'] = len(self.completed)
        write_json(self.directory / 'session.json', self.session)
        self.session_events.close()


def main():
    rclpy.init()
    node = None
    try:
        node = ExperimentLogger()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
