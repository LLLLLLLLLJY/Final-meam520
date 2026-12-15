"""Read one or more run directories. Print a CSV; never estimate score from releases.

Example: python3 summarize_runs.py ~/meam520_project_runs/2026* > metrics.csv
Each argument is a folder containing events.jsonl and result.json. No ROS required.
"""
import argparse
import csv
import json
import math
import sys
from pathlib import Path


def read_run(folder):
    result = json.loads((folder / 'result.json').read_text(encoding='utf8'))
    rows = [json.loads(s) for s in (folder / 'events.jsonl').read_text(encoding='utf8').splitlines() if s.strip()]
    def select(name):
        return [e for e in rows if e['event'] == name]
    def seconds(e):
        return float(e['elapsed_ros_s'])
    if not rows or rows[0]['event'] != 'start' or rows[-1]['event'] != 'finish':
        raise ValueError('missing start or finish event')
    meta, end = rows[0], rows[-1]
    if not all(result.get(k) == meta.get(k) for k in meta
               if k not in {'event', 'elapsed_ros_s', 'elapsed_wall_s'}):
        raise ValueError('run metadata disagree')
    if (result['details'] != end['details'] or result['status'] != end['status']
            or abs(result['elapsed_ros_s'] - seconds(end)) > .1):
        raise ValueError('terminal status or time disagree')
    cameras, closes = select('camera'), select('close_look')
    starts, stops = select('move_begin'), select('move_end')
    paired = len(starts) == len(stops) and all(seconds(b) >= seconds(a) for a,b in zip(starts,stops))
    errors = [abs(x-y) for a,b in zip(starts,stops)
              for x,y in zip(a['target_q'],b['measured_q'])] if paired else []
    def stamps(event):
        return ' | '.join('%.3f' % seconds(e) for e in select(event))
    checks = select('placement_check')
    sres = select('static_result')
    stop = seconds(sres[0]) if sres else None
    logged = [seconds(e) for e in cameras]
    phases = [seconds(e) for e in select('dynamic_attempt')]
    windows = [sum(t <= x < u for x in logged) for t,u in zip(phases, phases[1:] + [math.inf])]
    # The following attempt intervals include transfers and late static activity, if any.
    return dict(run=folder.name, environment=result['environment'], team=result['team'],
                stage=result['stage'], budget_s=result['budget_s'], static_limit=result.get('static_blocks'),
                gripper=result.get('gripper'), goal_y_m=result.get('goal_y'),
                camera_model=json.dumps(result['robot_like'],sort_keys=True) if result.get('robot_like') else '',
                status=result['status'], elapsed_ros_s=round(result['elapsed_ros_s'],3),
                events=len(rows), camera_logged=len(cameras),
                camera_nonempty=sum(bool(e['blocks']) for e in cameras),
                camera_before_static_result=sum(x < stop for x in logged) if stop is not None else '',
                camera_per_attempt_interval=' | '.join(map(str,windows)),
                extra_source_views=len(select('extra_source_view')), static_targets=len(select('static_target')),
                close_look_seen=sum(bool(e['seen']) for e in closes), close_look_records=len(closes),
                close_look_skipped=len(select('close_look_skipped')),
                close_requests=len(select('close_requested')), open_requests=len(select('open_requested')),
                moves_finished=len(stops),
                motion_s=round(sum(seconds(b)-seconds(a) for a,b in zip(starts,stops)),3) if paired else '',
                max_joint_difference_rad=round(max(errors),7) if errors else '',
                static_end_s=round(stop,3) if stop is not None else '',
                initial_static_releases=sres[0]['result'].get('released') if sres else '',
                initial_static_verified=sres[0]['result'].get('placed') if sres else '',
                attempt_times_s=stamps('dynamic_attempt'), attempts=len(phases),
                choices=len(select('turntable_choice')), no_candidate_s=stamps('turntable_no_candidate'),
                dynamic_grasp_events=len(select('dynamic_grasp')),
                dynamic_releases=sum(int(r['result'].get('released',0)) for r in select('dynamic_place')),
                fallback_logged=len(select('static_after')),
                mount_checks=len(select('mount_check')),
                mount_corrections=sum(bool(e.get('applied')) for e in select('mount_check')),
                blind_s=stamps('gripper_blind'), probes=len(select('gripper_probe')),
                blocked_closes=len(select('close_did_not_move')),
                contact_s=stamps('place_contact'), emergency_release_s=stamps('dropped_on_goal'),
                all_release_times_s=' | '.join('%.3f' % seconds(e) for e in rows
                                              if e['event'] in {'released', 'dropped_on_goal'}),
                all_releases=len(select('released')) + len(select('dropped_on_goal')),
                verified_events=sum(bool(e['verified']) for e in checks), checks=len(checks),
                final_static_manual='', final_dynamic_manual='', score_manual='', evidence_id_manual='')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folders', type=Path, nargs='+')
    args = parser.parse_args()
    writer = None
    failed = 0
    for folder in args.folders:
        try:
            row = read_run(folder)
        except (OSError, KeyError, TypeError, ValueError) as error:
            print(f'Check {folder}: {error}', file=sys.stderr)
            failed += 1
            continue
        if writer is None:
            writer = csv.DictWriter(sys.stdout, fieldnames=list(row), lineterminator='\n')
            writer.writeheader()
        writer.writerow(row)
    raise SystemExit(int(failed != 0))
