"""Compare public posture trial phases using independent evaluation telemetry."""

import argparse
import bisect
import json
import math
from pathlib import Path
import statistics
from collections import defaultdict


def read_rows(path):
    rows = []
    for line in path.read_text(encoding='utf-8-sig').splitlines():
        try:
            rows.append(json.loads(line))
        except json.JSONDecodeError:
            continue
    return rows


def angles(q):
    x, y, z, w = q
    return (math.atan2(2 * (w*x + y*z), 1 - 2 * (x*x + y*y)),
            math.asin(max(-1.0, min(1.0, 2 * (w*y - z*x)))))


def stats(values):
    if not values:
        return None
    return dict(count=len(values), min=min(values), median=statistics.median(values),
                max=max(values), mean=statistics.fmean(values))


def replay_raw_frames(frames, step=.001):
    """Reconstruct complete force runs after sorting all received physics frames."""
    by_time = {}
    duplicates = conflicts = arrival_negative = 0
    previous_arrival = None
    contact_time_deltas = []
    for row in frames:
        now = row['t']
        if previous_arrival is not None and now < previous_arrival - 1e-9:
            arrival_negative += 1
        previous_arrival = now
        key = round(now, 9)
        if key in by_time:
            duplicates += 1
            if row['f'] != by_time[key]['f']:
                conflicts += 1
        else:
            by_time[key] = row
        for _, contact_time, _ in row['f']:
            if contact_time >= 0:
                contact_time_deltas.append(now - contact_time)
    ordered = sorted(by_time.items())
    active = {}
    runs = []
    gaps = []
    previous_time = None

    def finish(pair):
        run = active.pop(pair)
        run['duration_s'] = run.pop('sample_count') * step
        run['qualifying'] = run['duration_s'] >= .02 - 1e-9
        run['qualifying_time_s'] = run['start_s'] + .02 if run['qualifying'] else None
        runs.append(run)

    for now, row in ordered:
        if previous_time is not None and now - previous_time > step * 1.5:
            gaps.append(dict(start_s=previous_time, end_s=now, gap_s=now-previous_time))
            for pair in list(active):
                finish(pair)
        forces = defaultdict(float)
        for pair, _, force in row['f']:
            forces[pair] += force
        for pair in list(active):
            if forces[pair] < 5.0:
                finish(pair)
        for pair, force in forces.items():
            if force < 5.0:
                continue
            if pair not in active:
                active[pair] = dict(pair=pair, start_s=now-step, end_s=now,
                                    sample_count=0, peak_force_n=0.0)
            run = active[pair]
            run['sample_count'] += 1
            run['end_s'] = now
            run['peak_force_n'] = max(run['peak_force_n'], force)
        previous_time = now
    for pair in list(active):
        finish(pair)
    return dict(
        frames_received=len(frames), frames_unique=len(ordered),
        first_time_s=ordered[0][0] if ordered else None,
        last_time_s=ordered[-1][0] if ordered else None,
        duplicate_frames=duplicates, conflicting_duplicate_frames=conflicts,
        negative_arrival_deltas=arrival_negative,
        sorted_max_gap_s=max((b[0] - a[0] for a, b in zip(ordered, ordered[1:])),
                             default=0.0),
        contact_outer_minus_inner_time_s=stats(contact_time_deltas),
        gaps=gaps, force_runs=runs,
        qualifying_force_runs=[r for r in runs if r['qualifying']],
    )


def analyze(results, run):
    intervention = read_rows(results / f'{run}.external-interventions.jsonl')
    telemetry = read_rows(results / f'{run}.telemetry.jsonl')
    contacts = read_rows(results / f'{run}.contacts.jsonl')
    phases = [r for r in intervention if r.get('type') == 'phase']
    truth = [r for r in telemetry if r.get('type') == 'truth']
    commands = sorted((r for r in telemetry if r.get('type') == 'cmd_vel'),
                      key=lambda r: r['sim_s'])
    command_times = [r['sim_s'] for r in commands]
    collisions = [r for r in contacts if r.get('type') == 'collision']
    heartbeats = [r for r in contacts if r.get('type') == 'physics_heartbeat']
    output = dict(run=run, diagnostic_only=True, phases=[])
    raw_path = results / f'{run}.contacts.raw.jsonl'
    if not raw_path.exists():
        raw_path = results / f'{run}.contacts.jsonl.raw.jsonl'
    raw = replay_raw_frames(read_rows(raw_path)) if raw_path.exists() else None
    last_time = max([r.get('sim_s', 0.0) for r in intervention + telemetry]
                    + [r.get('time_s', r.get('last_time_s', 0.0)) for r in contacts]
                    + [0.0])

    def command_at(now):
        index = bisect.bisect_right(command_times, now) - 1
        if index < 0:
            return None
        row = commands[index]
        return row if now - row['sim_s'] <= .5 else None

    def matching(now):
        row = command_at(now)
        return (row is not None and abs(row['vx'] - .2) <= .03
                and abs(row['vy']) <= .02 and abs(row['wz']) <= .08)

    def motion_mode(now):
        row = command_at(now)
        if row is None:
            return 'unknown'
        if abs(row['wz']) > .08 or abs(row['vy']) > .02:
            return 'turning_or_lateral'
        if .17 <= row['vx'] <= .23:
            return 'straight_cruise'
        if .10 <= row['vx'] < .17:
            return 'straight_approach'
        return 'other'

    for i, phase in enumerate(phases):
        start = phase['sim_s']
        end = phases[i + 1]['sim_s'] if i + 1 < len(phases) else last_time
        if end <= start:
            continue
        actual = [r for r in truth if start <= r['sim_s'] < end]
        commanded = [r for r in commands if start <= r['sim_s'] < end]
        events = [r for r in collisions if start <= r['time_s'] < end]
        matched_actual = [r for r in actual if matching(r['sim_s'])]
        matched_events = [r for r in events if matching(r['time_s'])]
        rolls_pitches = [angles(r['q']) for r in actual]
        intervals = [r for r in heartbeats
                     if r['time_s'] > start and r['interval_start_s'] < end]
        physics_coverage = bool(intervals and
                                intervals[0]['interval_start_s'] <= start and
                                intervals[-1]['time_s'] >= end and
                                max(r['interval_max_message_gap_s']
                                    for r in intervals) <= .0015)
        forbidden_peak = max((r['interval_max_forbidden_force_n']
                              for r in intervals), default=None)
        phase_report = dict(
            phase='after_restore' if phase['phase'] == 'complete' else phase['phase'],
            start_s=start, end_s=end, duration_s=end-start,
            command_count=len(commanded),
            command_matched_fraction=(sum(matching(r['sim_s']) for r in commanded)
                                      / len(commanded) if commanded else None),
            command_vx_mps=stats([r['vx'] for r in commanded]),
            command_abs_wz_rps=stats([abs(r['wz']) for r in commanded]),
            actual_height_m=stats([r['z'] for r in actual]),
            matched_actual_height_m=stats([r['z'] for r in matched_actual]),
            actual_horizontal_speed_mps=stats([math.hypot(r['vx'], r['vy']) for r in actual]),
            actual_abs_roll_rad=stats([abs(a[0]) for a in rolls_pitches]),
            actual_abs_pitch_rad=stats([abs(a[1]) for a in rolls_pitches]),
            qualifying_collision_events=len(events),
            qualifying_events_per_s=len(events)/(end-start),
            matched_qualifying_collision_events=len(matched_events),
            collision_event_force_n=stats([r['force_n'] for r in events]),
            collision_pairs=sorted(set(r['pair'] for r in events)),
            contact_full_physics_coverage=physics_coverage,
            contact_interval_count=len(intervals),
            contact_interval_start_s=intervals[0]['interval_start_s'] if intervals else None,
            contact_interval_end_s=intervals[-1]['time_s'] if intervals else None,
            contact_max_gap_s=max((r['interval_max_message_gap_s']
                                   for r in intervals), default=None),
            forbidden_force_peak_n_including_boundary_intervals=forbidden_peak,
            forbidden_contact_samples_including_boundary_intervals=sum(
                r['interval_forbidden_samples'] for r in intervals),
            forbidden_force_below_threshold_proven=(
                physics_coverage and forbidden_peak is not None and forbidden_peak < 5),
        )
        if raw is not None:
            raw_runs = [r for r in raw['force_runs'] if r['start_s'] < end and r['end_s'] > start]
            raw_qualifying = [r for r in raw_runs if r['qualifying']]
            raw_coverage = bool(raw['frames_unique'] and
                                raw['first_time_s'] - .001 <= start and
                                raw['last_time_s'] >= end and
                                not raw['conflicting_duplicate_frames'] and
                                not any(g['start_s'] < end and g['end_s'] > start
                                        for g in raw['gaps']))
            phase_report.update(
                raw_full_physics_coverage=raw_coverage,
                raw_force_run_count=len(raw_runs),
                raw_qualifying_runs_overlapping_phase=len(raw_qualifying),
                raw_collision_free_proven=raw_coverage and not raw_qualifying,
                raw_max_continuous_force_duration_s=max(
                    (min(r['end_s'], end) - max(r['start_s'], start) for r in raw_runs),
                    default=0.0),
                raw_qualifying_events_by_motion_mode={mode: sum(
                    start <= r['qualifying_time_s'] < end
                    and motion_mode(r['qualifying_time_s']) == mode
                    for r in raw_qualifying)
                    for mode in ('straight_cruise', 'straight_approach',
                                 'turning_or_lateral', 'other', 'unknown')},
            )
        output['phases'].append(phase_report)
    output['contact_summary'] = next((r for r in reversed(contacts)
                                      if r.get('type') == 'summary'), None)
    if raw is not None:
        output['raw_contact_replay'] = {k: v for k, v in raw.items() if k != 'force_runs'}
    output['limitations'] = [
        'An external posture intervention does not validate the self-contained participant image.',
        'Collision event force is measured when the 20 ms threshold is reached, not every force sample.',
        'A phase with no qualifying event proves absence only with contact coverage at the physics rate.',
    ]
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--results', type=Path,
                        default=Path(__file__).resolve().parent / 'results')
    parser.add_argument('--run', required=True)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    report = analyze(args.results, args.run)
    encoded = json.dumps(report, indent=2, ensure_ascii=False)
    if args.output:
        args.output.write_text(encoded + '\n', encoding='utf-8')
    print(encoded)


if __name__ == '__main__':
    main()
