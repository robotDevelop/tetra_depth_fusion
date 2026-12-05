"""Export completed trials without treating missing measurements as zero."""
import argparse
import json
import math
import os
from pathlib import Path
import shutil
import statistics
import subprocess
import tempfile
import time

from .experiment_io import digest, utc_now, write_csv, write_json


def numeric(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def read_runs(root):
    rows = []
    seen = set()
    for metadata_file in sorted(Path(root).expanduser().rglob('metadata.json')):
        folder = metadata_file.parent
        metadata = json.loads(metadata_file.read_text())
        if 'run_id' not in metadata or 'observed_start_ros_s' not in metadata:
            continue
        identity = (metadata['session_id'], metadata['run_id'])
        if identity in seen:
            raise ValueError(f'Duplicate run copied into input tree: {identity}')
        seen.add(identity)
        summary_file = folder / 'summary.json'
        row = json.loads(summary_file.read_text()) if summary_file.exists() else dict(
            run_id=metadata['run_id'], session_id=metadata['session_id'],
            experiment=metadata['options']['experiment_name'], scenario=metadata['scenario'],
            local_planner=metadata['local_planner'], data_kind=metadata['options']['data_kind'],
            outcome='incomplete', trial_complete=False, exclusion_reason='missing_summary')
        label_file = folder / 'annotations.json'
        label = json.loads(label_file.read_text()) if label_file.exists() else {}
        collision_count = label.get('physical_collision_count')
        if collision_count is not None and (type(collision_count) is not int or collision_count < 0):
            raise ValueError(f'Invalid physical_collision_count in {label_file}')
        row['physical_collision_count'] = label.get('physical_collision_count')
        row['review_notes'] = label.get('notes', '')
        row['manual_exclusion'] = label.get('exclude_reason', '')
        row['comparison_eligible'] = int(bool(row.get('trial_complete')) and not row['manual_exclusion']
                                         and row.get('outcome') in ('succeeded', 'aborted', 'canceled'))
        row['motion_valid'] = int(numeric(row.get('path_length_m')) and
                                  (row.get('odom_coverage_ratio') or 0) >= 0.9 and not row.get('odom_jumps'))
        row['depth_metric_valid'] = int(numeric(row.get('depth_clearance_min_m')) and
                                        (row.get('depth_fresh_ratio') or 0) >= 0.9)
        row['collision_reviewed'] = int(numeric(row.get('physical_collision_count')))
        row['collision_trial'] = int((row.get('physical_collision_count') or 0) > 0)
        row['config_id'] = (row.get('config_sha256') or row['session_id'])[:12]
        # Do not pool unknown maps/configs or different CPU measurement scopes.
        condition = {key: row.get(key) for key in ('experiment', 'scenario', 'data_kind',
                     'map_sha256', 'common_config_sha256', 'controller_cpu_scope',
                     'record_bag', 'record_raw_depth', 'sample_rate_hz', 'use_sim_time')}
        if not condition['map_sha256'] or not condition['common_config_sha256']:
            condition['unverified_session'] = row['session_id']
        row['condition_id'] = digest(condition)[:12]
        row['group_id'] = digest([condition, row.get('local_planner'), row['config_id']])[:16]
        row['source_run_dir'] = str(folder.resolve())
        rows.append(row)
    return rows


def aggregate(rows):
    groups = {}
    for row in rows:
        groups.setdefault(row['group_id'], []).append(row)
    results = []
    for key, members in groups.items():
        first = members[0]
        trials = [r for r in members if r['comparison_eligible']]
        success = [r for r in trials if r['outcome'] == 'succeeded']
        durations = [r['duration_s'] for r in success if numeric(r.get('duration_s'))]
        paths = [r['path_length_m'] for r in success if r['motion_valid']]
        depths = [r['depth_clearance_min_m'] for r in trials if r['depth_metric_valid']]
        reviewed = [r for r in trials if r['collision_reviewed']]
        results.append(dict(
            group_id=key, condition_id=first['condition_id'], experiment=first['experiment'],
            scenario=first['scenario'], data_kind=first['data_kind'], local_planner=first['local_planner'],
            config_id=first['config_id'], controller_cpu_scope=first.get('controller_cpu_scope'),
            recorded_runs=len(members), excluded_runs=len(members)-len(trials),
            completed_trials=len(trials), successes=len(success),
            aborted=sum(r['outcome']=='aborted' for r in trials),
            canceled=sum(r['outcome']=='canceled' for r in trials),
            success_rate=len(success)/len(trials) if trials else None,
            successful_duration_n=len(durations),
            successful_duration_mean_s=statistics.mean(durations) if durations else None,
            successful_duration_sd_s=statistics.stdev(durations) if len(durations)>1 else None,
            successful_path_n=len(paths), successful_path_mean_m=statistics.mean(paths) if paths else None,
            depth_clearance_n=len(depths), mean_min_depth_clearance_m=statistics.mean(depths) if depths else None,
            collision_reviewed_trials=len(reviewed),
            collision_trials=sum(r['collision_trial'] for r in reviewed),
            collision_rate=sum(r['collision_trial'] for r in reviewed)/len(reviewed) if reviewed else None,
        ))
    return results


def export_xlsx(payload, output):
    from ament_index_python.packages import get_package_share_directory
    default = Path.home()/'.cache/codex-runtimes/codex-primary-runtime/dependencies/node'
    runtime = Path(os.environ.get('TETRA_ARTIFACT_RUNTIME', str(default))).expanduser()
    modules, node = runtime/'node_modules', runtime/'bin/node'
    if not (modules/'@oai/artifact-tool').is_dir() or not node.exists():
        raise RuntimeError('XLSX exporter needs the artifact-tool runtime; CSV/JSON exports are already saved. '
                           'Set TETRA_ARTIFACT_RUNTIME to its node directory.')
    share = Path(get_package_share_directory('tetra_navigation2'))
    with tempfile.TemporaryDirectory(prefix='tetra_excel_') as directory:
        work = Path(directory)
        (work/'node_modules').symlink_to(modules, target_is_directory=True)
        shutil.copyfile(share/'report/export_report.mjs', work/'export_report.mjs')
        subprocess.run([str(node), str(work/'export_report.mjs'), str(payload.resolve()), str(output.resolve())], check=True)


def main():
    parser = argparse.ArgumentParser(description='TETRA experiment reports and human collision labels')
    commands = parser.add_subparsers(dest='command', required=True)
    export = commands.add_parser('export', help='Rebuild CSV/JSON and optional Excel comparisons')
    export.add_argument('--input', default='~/tetra_experiments')
    export.add_argument('--output-dir')
    export.add_argument('--xlsx', action='store_true')
    label = commands.add_parser('label', help='Label a completed run without editing recorded measurements')
    label.add_argument('run_directory')
    label.add_argument('--collisions', type=int)
    label.add_argument('--notes')
    label.add_argument('--exclude', help='Reason to omit this trial from comparison')
    label.add_argument('--clear-exclusion', action='store_true')
    args = parser.parse_args()
    if args.command == 'label':
        folder = Path(args.run_directory).expanduser()
        if not (folder/'summary.json').exists():
            parser.error('Choose a completed run directory containing summary.json')
        if args.collisions is not None and args.collisions < 0:
            parser.error('--collisions must be zero or positive')
        target = folder/'annotations.json'
        annotations = json.loads(target.read_text()) if target.exists() else {}
        if args.collisions is not None:
            annotations['physical_collision_count'] = args.collisions
        if args.notes is not None:
            annotations['notes'] = args.notes
        if args.exclude is not None:
            annotations['exclude_reason'] = args.exclude
        if args.clear_exclusion:
            annotations['exclude_reason'] = ''
        annotations['reviewed_utc'] = utc_now()
        with (folder/'annotation_history.jsonl').open('a', encoding='utf-8') as stream:
            stream.write(json.dumps(annotations, ensure_ascii=False) + '\n')
        write_json(target, annotations)
        print(target)
        return
    root = Path(args.input).expanduser()
    rows = read_runs(root)
    if not rows:
        parser.error(f'No run metadata found under {root}')
    output = Path(args.output_dir).expanduser() if args.output_dir else root/'reports'/time.strftime('%Y%m%dT%H%M%S', time.gmtime())
    output.mkdir(parents=True, exist_ok=True)
    comparisons = aggregate(rows)
    write_csv(output/'runs.csv', rows)
    write_csv(output/'comparison.csv', comparisons)
    payload = dict(generated_utc=utc_now(), source_root=str(root.resolve()), runs=rows, comparisons=comparisons)
    write_json(output/'report.json', payload)
    if args.xlsx:
        export_xlsx(output/'report.json', output/'comparison.xlsx')
    print(f'Exported {len(rows)} runs, {len(comparisons)} comparison groups: {output}')


if __name__ == '__main__':
    main()
