"""Metric definitions independent of ROS, with explicit missing-data handling."""
import math

import numpy as np


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def point_polygon_distances(points, polygon):
    """XY distance to the body polygon; returns zero for points inside it."""
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    polygon = np.asarray(polygon, dtype=float).reshape(-1, 2)
    if len(polygon) < 3:
        raise ValueError('The robot footprint needs at least three vertices')
    distances = np.full(len(points), np.inf)
    inside = np.zeros(len(points), dtype=bool)
    for a, b in zip(polygon, np.roll(polygon, -1, axis=0)):
        edge = b - a
        length2 = float(edge @ edge)
        if length2 == 0:
            continue
        fraction = np.clip((points - a) @ edge / length2, 0, 1)
        distances = np.minimum(distances, np.linalg.norm(points - a - fraction[:, None] * edge, axis=1))
        if b[1] != a[1]:
            crosses = (a[1] > points[:, 1]) != (b[1] > points[:, 1])
            x_cross = a[0] + (points[:, 1] - a[1]) * edge[0] / edge[1]
            inside ^= crosses & (points[:, 0] < x_cross)
    distances[inside] = 0.0
    return distances


def path_length(points):
    p = np.asarray(points, dtype=float).reshape(-1, 2)
    return float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum()) if len(p) > 1 else None


def point_path_distance(point, path):
    p = np.asarray(path, dtype=float).reshape(-1, 2)
    if len(p) < 2:
        return None
    edges = np.diff(p, axis=0)
    length2 = np.sum(edges * edges, axis=1)
    valid = length2 > 1e-12
    if not valid.any():
        return float(np.linalg.norm(p[0] - point))
    starts, edges, length2 = p[:-1][valid], edges[valid], length2[valid]
    f = np.clip(np.sum((point - starts) * edges, axis=1) / length2, 0, 1)
    return float(np.linalg.norm(point - starts - f[:, None] * edges, axis=1).min())


class Samples:
    """Online moments; percentiles are calculated from the saved time series."""
    def __init__(self):
        self.n = 0
        self.total = self.total2 = 0.0
        self.minimum = self.maximum = None

    def add(self, value):
        if value is None or not math.isfinite(value):
            return
        self.n += 1
        self.total += value
        self.total2 += value * value
        self.minimum = value if self.minimum is None else min(self.minimum, value)
        self.maximum = value if self.maximum is None else max(self.maximum, value)

    def mean(self):
        return self.total / self.n if self.n else None

    def rms(self):
        return math.sqrt(self.total2 / self.n) if self.n else None


class MotionMetrics:
    def __init__(self, max_gap=0.5, max_speed=1.5, cutoff_hz=3.0,
                 stop_speed=0.02, stop_yaw_rate=0.05, min_stop_s=1.0):
        self.max_gap, self.max_speed, self.cutoff_hz = max_gap, max_speed, cutoff_hz
        self.stop_speed, self.stop_yaw_rate, self.min_stop_s = stop_speed, stop_yaw_rate, min_stop_s
        self.previous = self.filtered = self.previous_accel = None
        self.samples = self.gaps = self.jumps = self.out_of_order = 0
        self.distance = self.rotation = self.covered = self.stopped = 0.0
        self.stop_streak = 0.0
        self.stop_events = self.turn_reversals = 0
        self.last_turn = 0
        self.accel_energy = self.angular_accel_energy = self.accel_duration = 0.0
        self.jerk_energy = self.jerk_duration = 0.0
        self.latest = {}

    def update(self, stamp, x, y, yaw, vx, vy, wz):
        current = (stamp, x, y, yaw, vx, vy, wz)
        if not all(math.isfinite(v) for v in current):
            return False
        if self.previous is not None and stamp <= self.previous[0]:
            self.out_of_order += 1
            return False
        self.samples += 1
        self.latest = dict(odom_stamp_s=stamp, x_odom_m=x, y_odom_m=y, yaw_odom_rad=yaw,
                           vx_mps=vx, vy_mps=vy, wz_radps=wz,
                           acceleration_mps2=None, angular_acceleration_radps2=None, jerk_mps3=None)
        velocity = np.array([vx, vy, wz], dtype=float)
        if self.previous is not None:
            dt = stamp - self.previous[0]
            distance = math.hypot(x - self.previous[1], y - self.previous[2])
            if dt > self.max_gap or distance > self.max_speed * dt + 0.02:
                self.gaps += int(dt > self.max_gap)
                self.jumps += int(distance > self.max_speed * dt + 0.02)
                self.filtered = self.previous_accel = None
                self.stop_streak = 0.0
                self.last_turn = 0
            else:
                self.covered += dt
                self.distance += distance
                self.rotation += abs(wrap_angle(yaw - self.previous[3]))
                stopped = math.hypot(vx, vy) < self.stop_speed and abs(wz) < self.stop_yaw_rate
                if stopped:
                    self.stopped += dt
                    before = self.stop_streak
                    self.stop_streak += dt
                    if before < self.min_stop_s <= self.stop_streak:
                        self.stop_events += 1
                else:
                    self.stop_streak = 0.0
                turn = 1 if wz > 0.1 else -1 if wz < -0.1 else 0
                if turn:
                    self.turn_reversals += int(self.last_turn != 0 and turn != self.last_turn)
                    self.last_turn = turn
                if self.filtered is not None:
                    alpha = 1 - math.exp(-2 * math.pi * self.cutoff_hz * dt)
                    filtered = self.filtered + alpha * (velocity - self.filtered)
                    acceleration = (filtered - self.filtered) / dt
                    self.accel_energy += float(acceleration[:2] @ acceleration[:2]) * dt
                    self.angular_accel_energy += acceleration[2] ** 2 * dt
                    self.accel_duration += dt
                    self.latest['acceleration_mps2'] = float(np.linalg.norm(acceleration[:2]))
                    self.latest['angular_acceleration_radps2'] = float(acceleration[2])
                    if self.previous_accel is not None:
                        jerk = (acceleration[:2] - self.previous_accel[:2]) / dt
                        self.jerk_energy += float(jerk @ jerk) * dt
                        self.jerk_duration += dt
                        self.latest['jerk_mps3'] = float(np.linalg.norm(jerk))
                    self.previous_accel = acceleration
                    velocity = filtered
        self.filtered = velocity
        self.previous = current
        return True

    def summary(self, observed_duration):
        valid = self.covered > 0
        return {
            'odom_samples': self.samples, 'odom_covered_s': self.covered,
            'odom_coverage_ratio': min(1.0, self.covered / observed_duration) if observed_duration > 0 else None,
            'odom_gaps': self.gaps, 'odom_jumps': self.jumps, 'odom_out_of_order': self.out_of_order,
            'path_length_m': self.distance if valid else None,
            'rotation_rad': self.rotation if valid else None,
            'mean_speed_mps': self.distance / self.covered if valid else None,
            'stopped_time_s': self.stopped if valid else None,
            'stop_events': self.stop_events if valid else None,
            'angular_direction_changes': self.turn_reversals if valid else None,
            'acceleration_rms_mps2': math.sqrt(self.accel_energy / self.accel_duration) if self.accel_duration else None,
            'angular_acceleration_rms_radps2': math.sqrt(self.angular_accel_energy / self.accel_duration) if self.accel_duration else None,
            'jerk_rms_mps3': math.sqrt(self.jerk_energy / self.jerk_duration) if self.jerk_duration else None,
        }
