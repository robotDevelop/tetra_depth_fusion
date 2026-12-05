import json
import math

import numpy as np
import pytest

from tetra_navigation2.experiment_metrics import MotionMetrics, point_polygon_distances, point_path_distance
from tetra_navigation2.experiment_report import aggregate, read_runs


def test_clearance_is_from_body_edge_and_path_uses_segments():
    footprint = [[.24, .26], [-.49, .26], [-.49, -.26], [.24, -.26]]
    distances = point_polygon_distances([[.34, 0], [0, .36], [0, 0], [.34, .36]], footprint)
    np.testing.assert_allclose(distances, [.1, .1, 0, math.sqrt(.02)], atol=1e-12)
    assert point_path_distance(np.array([1., .2]), [[0, 0], [2, 0]]) == pytest.approx(.2)


def test_constant_speed_distance_smoothness_and_missing_data():
    empty = MotionMetrics().summary(10)
    assert empty['path_length_m'] is None and empty['mean_speed_mps'] is None
    motion = MotionMetrics()
    for i in range(201):
        t = i * .05
        motion.update(t, .2*t, 0, 0, .2, 0, 0)
    result = motion.summary(10)
    assert result['path_length_m'] == pytest.approx(2.)
    assert result['mean_speed_mps'] == pytest.approx(.2)
    assert result['odom_coverage_ratio'] == pytest.approx(1.)
    assert result['acceleration_rms_mps2'] == 0
    assert result['jerk_rms_mps3'] == 0


def test_gaps_and_localization_jumps_are_not_integrated():
    motion = MotionMetrics()
    motion.update(0, 0, 0, 0, 0, 0, 0)
    motion.update(1, 1, 0, 0, 0, 0, 0)
    motion.update(1.1, 8, 0, 0, 0, 0, 0)
    motion.update(1.2, 8.01, 0, 0, .1, 0, 0)
    assert not motion.update(1.1, 9, 0, 0, .1, 0, 0)
    result = motion.summary(1.2)
    assert result['path_length_m'] == pytest.approx(.01)
    assert result['odom_gaps'] == 1 and result['odom_jumps'] == 1
    assert result['odom_out_of_order'] == 1


def test_stop_events_and_yaw_wrap():
    motion = MotionMetrics()
    for i in range(16):
        motion.update(i*.1, 0, 0, math.pi-.01 if i == 0 else -math.pi+.01, 0, 0, 0)
    result = motion.summary(1.5)
    assert result['stop_events'] == 1
    assert result['stopped_time_s'] == pytest.approx(1.5)
    assert result['rotation_rad'] == pytest.approx(.02)


def test_report_denominators_missing_labels_and_incomplete_trials(tmp_path):
    for i, outcome in enumerate(['succeeded', 'succeeded', 'canceled', 'interrupted']):
        folder = tmp_path/f'run_{i}'
        folder.mkdir()
        metadata = dict(session_id='test', run_id=str(i), observed_start_ros_s=10,
                        scenario='box', local_planner='dwb', options=dict(experiment_name='avoidance', data_kind='synthetic'))
        (folder/'metadata.json').write_text(json.dumps(metadata))
        summary = dict(run_id=str(i), session_id='test', experiment='avoidance', scenario='box',
                       data_kind='synthetic', local_planner='dwb', outcome=outcome,
                       trial_complete=outcome != 'interrupted', duration_s=10+i*2,
                       path_length_m=2.0, odom_coverage_ratio=1., odom_jumps=0,
                       config_sha256='config', common_config_sha256='common', map_sha256='map',
                       depth_clearance_min_m=None, depth_fresh_ratio=0.)
        (folder/'summary.json').write_text(json.dumps(summary))
        if i == 0:
            (folder/'annotations.json').write_text('{"physical_collision_count":0}')
    rows = read_runs(tmp_path)
    result = aggregate(rows)[0]
    assert result['completed_trials'] == 3 and result['excluded_runs'] == 1
    assert result['success_rate'] == pytest.approx(2/3)
    assert result['successful_duration_mean_s'] == 11
    assert result['successful_duration_sd_s'] == pytest.approx(math.sqrt(2))
    assert result['collision_reviewed_trials'] == 1
    assert result['collision_rate'] == 0
    assert result['mean_min_depth_clearance_m'] is None


def test_missing_summary_is_reported_as_incomplete(tmp_path):
    metadata = dict(session_id='unfinished', run_id='goal', observed_start_ros_s=10,
                    scenario='box', local_planner='mppi',
                    options=dict(experiment_name='avoidance', data_kind='synthetic'))
    (tmp_path/'metadata.json').write_text(json.dumps(metadata))
    rows = read_runs(tmp_path)
    assert rows[0]['outcome'] == 'incomplete'
    assert rows[0]['comparison_eligible'] == 0
    assert aggregate(rows)[0]['success_rate'] is None
