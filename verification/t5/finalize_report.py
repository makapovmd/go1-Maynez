"""Finalize a closed evaluation with independent raw contact evidence."""

import argparse
import json
import math
from pathlib import Path

from contact_review import review


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--report', type=Path, required=True)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    output_path = args.output or args.report
    report = json.loads(args.report.read_text(encoding='utf-8-sig'))
    run_manifest = json.loads(args.report.with_suffix('.run.json').read_text(encoding='utf-8-sig'))
    raw_path = args.report.with_suffix('.contacts.raw.jsonl')
    contact = review(raw_path, report['started_sim_s'], report['finished_sim_s'])
    observer_status_path = args.report.with_suffix('.contacts.jsonl')
    observer_rows = [json.loads(line) for line in observer_status_path.read_text(encoding='utf-8-sig').splitlines() if line.strip()]
    observer_summary = next((row for row in reversed(observer_rows) if row.get('type') == 'summary'), None)
    direct_observer = 'ContactManager direct' in run_manifest.get('contact_observer', '')
    observer_integrity = not direct_observer or (
        observer_summary is not None
        and observer_summary.get('read_errors') == 0
        and observer_summary.get('non_increasing_update_count') == 0
        and math.isclose(observer_summary.get('physics_step_s', 0.), .001, abs_tol=1e-12)
        and observer_summary.get('last_flushed_sim_s', -1.) >= report['finished_sim_s'] - 1e-9
        and observer_summary.get('stop_reason') == 'stop_file')
    contact['direct_observer'] = direct_observer
    contact['observer_summary'] = observer_summary
    contact['observer_integrity_proven'] = observer_integrity
    if not observer_integrity:
        contact['collision_free_proven'] = False
        contact['proof_method'] = 'Direct observer integrity was not established (summary, errors, time order, physics step, final flush or clean stop).'
    contact_path = output_path.with_suffix('.contact-review.json')
    contact_path.write_text(json.dumps(contact, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    goal = report['goal']
    official_goal = (math.isclose(goal['x'], 22.7, abs_tol=1e-9)
                     and math.isclose(goal['y'], 0., abs_tol=1e-9)
                     and math.isclose(goal['yaw_rad'], 0., abs_tol=1e-9))
    intervention_path = args.report.with_suffix('.external-interventions.jsonl')
    self_contained = (not intervention_path.exists()
                      and not run_manifest.get('diagnostic_posture')
                      and not run_manifest.get('reused_simulator'))
    terminal_completions = {'physically_reached', 'sim_timeout',
                            'action_status_4', 'action_status_5', 'action_status_6'}
    completed_evaluation = (report.get('completion') in terminal_completions
                            and not report.get('partial', False)
                            and not report.get('incomplete_diagnostic', False))
    eligible = official_goal and self_contained and completed_evaluation
    report['full_run_completed'] = completed_evaluation
    report['self_contained_image_test'] = self_contained
    report['score_eligible'] = eligible
    report['online_collision_events'] = report.get('unacceptable_collisions', [])
    report['unacceptable_collisions'] = contact['qualifying_runs_overlapping_mission']
    report['raw_contact_review_file'] = str(contact_path.resolve())
    report['raw_contact_sha256'] = contact['raw_sha256']
    report['contact_monitor_full_physics_coverage'] = contact['contact_full_physics_coverage']
    report['collision_free_proof'] = contact['collision_free_proven']
    report['collision_free_threshold_proof'] = contact.get('force_below_threshold_proven', False)
    report['collision_free_proof_method'] = contact['proof_method']
    scores = {
        'goal': 15 if report['physically_reached'] else 0,
        'markers_50': 5 if report['marker_fraction'] >= .5 else 0,
        'markers_80': 7 if report['marker_fraction'] >= .8 else 0,
        'collision_free_goal': 8 if report['physically_reached'] and contact['collision_free_proven'] else 0,
    }
    report['score_components'] = scores if eligible else None
    report['local_score'] = sum(scores.values()) if eligible else None
    temporary = output_path.with_suffix(output_path.suffix + '.tmp')
    temporary.write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    temporary.replace(output_path)
    print(json.dumps({
        'report': str(output_path.resolve()), 'physically_reached': report['physically_reached'],
        'contact_full_physics_coverage': contact['contact_full_physics_coverage'],
        'qualifying_contacts': contact['qualifying_runs_overlapping_mission_count'],
        'collision_free_proven': contact['collision_free_proven'],
        'score_eligible': eligible, 'local_score': report['local_score'],
    }), flush=True)


if __name__ == '__main__':
    main()
