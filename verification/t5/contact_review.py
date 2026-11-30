"""Independently review mission contacts from every recorded physics frame."""

import argparse
import hashlib
import json
import math
from pathlib import Path

from posture_analyze import replay_raw_frames


def review(raw_path, start, end, physics_step=.001, maximum_gap=.0015):
    frames = []
    invalid = []
    digest = hashlib.sha256()
    with raw_path.open('rb') as source:
        for line_number, line in enumerate(source, 1):
            digest.update(line)
            try:
                row = json.loads(line)
                if not math.isfinite(row['t']) or not isinstance(row['f'], list):
                    raise ValueError('Invalid frame timestamp or force list')
                for pair, stamp, force in row['f']:
                    if (not isinstance(pair, str) or not math.isfinite(stamp)
                            or not math.isfinite(force) or force < 0.0):
                        raise ValueError('Invalid pair, contact timestamp or force')
                frames.append(row)
            except (ValueError, KeyError, TypeError) as error:
                invalid.append(dict(line=line_number, error=str(error)))
    replay = replay_raw_frames(frames, physics_step)
    times = sorted(set(round(r['t'], 9) for r in frames))
    gaps = [b-a for a, b in zip(times, times[1:]) if a < end and b > start]
    largest_gap = max(gaps, default=0.0)
    endpoints_covered = bool(times and times[0] <= start + 1e-9
                             and times[-1] >= end - 1e-9)
    physics_coverage = (endpoints_covered and largest_gap <= maximum_gap + 1e-9
                        and not invalid and not replay['conflicting_duplicate_frames'])

    offsets = []
    missing_contact_times = 0
    for row in frames:
        if row['t'] < start - physics_step or row['t'] > end + physics_step:
            continue
        for _, stamp, _ in row['f']:
            if stamp < 0.0:
                missing_contact_times += 1
            else:
                offsets.append(row['t'] - stamp)
        for field in ('ct_min', 'ct_max'):
            stamp = row.get(field, -1.0)
            if stamp >= 0.0:
                offsets.append(row['t'] - stamp)
    largest_time_offset = max((abs(value) for value in offsets), default=0.0)
    contact_times_match = not missing_contact_times and largest_time_offset <= 1e-9

    overlapping_runs = [r for r in replay['qualifying_force_runs']
                        if r['start_s'] < end and r['end_s'] > start]
    threshold_events_inside = [r for r in overlapping_runs
                               if start <= r['qualifying_time_s'] <= end]
    force_runs = [r for r in replay['force_runs']
                  if r['start_s'] < end and r['end_s'] > start]
    proven = physics_coverage and contact_times_match and not overlapping_runs
    report = dict(
        raw_file=str(raw_path.resolve()), raw_sha256=digest.hexdigest(),
        mission_start_s=start, mission_end_s=end, mission_duration_s=end-start,
        force_threshold_n=5.0, continuous_duration_threshold_s=.02,
        physics_step_s=physics_step, maximum_permitted_sample_gap_s=maximum_gap,
        raw_input_valid=not invalid, invalid_line_count=len(invalid),
        invalid_line_examples=invalid[:5],
        frames_received=replay['frames_received'], frames_unique=replay['frames_unique'],
        first_time_s=replay['first_time_s'], last_time_s=replay['last_time_s'],
        arrival_negative_delta_count=replay['negative_arrival_deltas'],
        duplicate_frames=replay['duplicate_frames'],
        conflicting_duplicate_frames=replay['conflicting_duplicate_frames'],
        sorted_max_gap_s=replay['sorted_max_gap_s'],
        mission_max_sample_gap_s=largest_gap,
        mission_endpoints_covered=endpoints_covered,
        contact_full_physics_coverage=physics_coverage,
        contact_times_match_outer=contact_times_match,
        missing_contact_timestamps=missing_contact_times,
        max_abs_contact_outer_time_offset_s=largest_time_offset,
        qualifying_runs_overlapping_mission=overlapping_runs,
        qualifying_runs_overlapping_mission_count=len(overlapping_runs),
        qualifying_threshold_events_inside_mission_count=len(threshold_events_inside),
        max_forbidden_continuous_duration_s=max(
            (min(r['end_s'], end) - max(r['start_s'], start) for r in force_runs),
            default=0.0),
        max_forbidden_force_n=max((r['peak_force_n'] for r in force_runs), default=0.0),
        collision_free_proven=proven,
        proof_method=(
            'Chronologically sorted raw physics frames cover the mission; no forbidden pair '
            'reached 5 N continuously for 20 ms, including runs crossing mission boundaries.'
            if proven else 'Absence of unacceptable mission collisions is not proven.'),
        scope='Contact evidence only; goal attainment and a self-contained participant image are assessed separately.',
    )
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--raw', type=Path, required=True)
    parser.add_argument('--start', type=float, required=True)
    parser.add_argument('--end', type=float, required=True)
    parser.add_argument('--report', type=Path, required=True)
    parser.add_argument('--physics-step', type=float, default=.001)
    parser.add_argument('--maximum-gap', type=float, default=.0015)
    args = parser.parse_args()
    if (not all(math.isfinite(v) for v in
                (args.start, args.end, args.physics_step, args.maximum_gap))
            or args.end <= args.start or args.physics_step <= 0.0 or args.maximum_gap <= 0.0):
        parser.error('Finite timestamps, end after start, and positive time steps are required')
    report = review(args.raw, args.start, args.end, args.physics_step, args.maximum_gap)
    encoded = json.dumps(report, ensure_ascii=False, indent=2)
    args.report.write_text(encoded + '\n', encoding='utf-8')
    print(encoded)


if __name__ == '__main__':
    main()
