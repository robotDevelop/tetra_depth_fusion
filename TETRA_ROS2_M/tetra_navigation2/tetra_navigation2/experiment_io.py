"""Durable run files and deterministic grouping for controlled comparisons."""
import csv
import hashlib
import json
import re
from datetime import datetime, timezone
from pathlib import Path


def utc_now():
    return datetime.now(timezone.utc).isoformat(timespec='milliseconds')


def safe_name(value):
    name = re.sub(r'[^\w.-]+', '_', value, flags=re.UNICODE).strip('._')
    return name[:80] or 'experiment'


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, ensure_ascii=False).encode()).hexdigest()


def write_json(path, value):
    path = Path(path)
    temporary = path.with_suffix(path.suffix + '.tmp')
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    temporary.replace(path)


def excel_safe(value):
    # User-supplied scenario names/notes must remain text when opened in Excel.
    if isinstance(value, str) and value.startswith(('=', '+', '-', '@', '\t', '\r')):
        return "'" + value
    return value


def write_csv(path, rows, fields=None):
    rows = list(rows)
    fields = fields or list(dict.fromkeys(key for row in rows for key in row))
    with Path(path).open('w', newline='', encoding='utf-8-sig') as stream:
        writer = csv.DictWriter(stream, fields, extrasaction='ignore')
        writer.writeheader()
        for row in rows:
            writer.writerow({key: excel_safe(value) for key, value in row.items()})


SERIES_FIELDS = [
    'ros_time_s', 'elapsed_s', 'odom_stamp_s', 'odom_age_s',
    'x_odom_m', 'y_odom_m', 'yaw_odom_rad', 'vx_mps', 'vy_mps', 'wz_radps',
    'acceleration_mps2', 'angular_acceleration_radps2', 'jerk_mps3',
    'cmd_raw_vx_mps', 'cmd_raw_wz_radps', 'cmd_final_vx_mps', 'cmd_final_wz_radps',
    'lidar_clearance_m', 'depth_clearance_m', 'costmap_clearance_m',
    'lidar_age_s', 'depth_age_s', 'costmap_age_s', 'path_error_m',
    'distance_remaining_m', 'nav2_recoveries',
    'bumper_raw', 'emg_raw', 'host_cpu_percent', 'controller_cpu_percent',
    'controller_rss_mb', 'logger_cpu_percent',
]


class RunFiles:
    def __init__(self, directory, metadata):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=False)
        write_json(self.directory / 'metadata.json', metadata)
        self.series = (self.directory / 'timeseries.csv').open('w', newline='', encoding='utf-8-sig')
        self.writer = csv.DictWriter(self.series, SERIES_FIELDS, extrasaction='ignore')
        self.writer.writeheader()
        self.events = (self.directory / 'events.jsonl').open('w', encoding='utf-8')

    def event(self, event):
        self.events.write(json.dumps(event, ensure_ascii=False, allow_nan=False) + '\n')
        self.events.flush()

    def row(self, row):
        self.writer.writerow(row)

    def flush(self):
        self.series.flush()
        self.events.flush()

    def finish(self, summary):
        self.flush()
        write_json(self.directory / 'summary.json', summary)
        write_csv(self.directory / 'summary.csv', [summary])
        self.series.close()
        self.events.close()
