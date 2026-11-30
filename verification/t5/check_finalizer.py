"""Check score eligibility using closed and interrupted synthetic episodes.

The fixture has three actual raw contact frames and a clean observer summary.
It exercises the finalizer, including raw replay, without ROS or a simulator.
No result from this synthetic fixture constitutes a navigation score.
"""

from contextlib import redirect_stdout
from io import StringIO
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from unittest.mock import patch

import finalize_report


def main():
    cases = [
        ('reached', 'physically_reached', True, 1., {}, {}, False, 35),
        ('timeout_markers', 'sim_timeout', False, .85, {}, {}, False, 12),
        ('action_succeeded_short', 'action_status_4', False, .6, {}, {}, False, 5),
        ('action_canceled', 'action_status_5', False, 0., {}, {}, False, 0),
        ('action_aborted_markers', 'action_status_6', False, .9, {}, {}, False, 12),
        ('interrupted_with_good_numbers', 'interrupted_diagnostic', True, 1., {}, {}, False, None),
        ('partial_with_terminal_status', 'physically_reached', True, 1., {'partial': True}, {}, False, None),
        ('incomplete_with_timeout', 'sim_timeout', False, 1., {'incomplete_diagnostic': True}, {}, False, None),
        ('missing_completion', None, True, 1., {}, {}, False, None),
        ('unknown_completion', 'running', True, 1., {}, {}, False, None),
        ('reused_simulator', 'physically_reached', True, 1., {}, {'reused_simulator': True}, False, None),
        ('external_intervention', 'physically_reached', True, 1., {}, {}, True, None),
    ]
    observed = []
    with TemporaryDirectory(prefix='t5-finalizer-check-') as directory:
        root = Path(directory)
        for name, completion, reached, fraction, fields, manifest_fields, intervention, expected in cases:
            report_path = root / (name + '.json')
            report = dict(started_sim_s=1., finished_sim_s=1.002,
                          goal=dict(x=22.7, y=0., yaw_rad=0.),
                          physically_reached=reached, marker_fraction=fraction,
                          completion=completion, **fields)
            manifest = dict(contact_observer='Gazebo ContactManager direct read-only SystemPlugin',
                            **manifest_fields)
            summary = dict(type='summary', read_errors=0, non_increasing_update_count=0,
                           physics_step_s=.001, last_flushed_sim_s=1.003, stop_reason='stop_file')
            report_path.write_text(json.dumps(report), encoding='utf-8')
            report_path.with_suffix('.run.json').write_text(json.dumps(manifest), encoding='utf-8')
            report_path.with_suffix('.contacts.jsonl').write_text(json.dumps(summary) + '\n', encoding='utf-8')
            raw = ''.join(json.dumps(dict(t=time, f=[])) + '\n' for time in [1., 1.001, 1.002])
            report_path.with_suffix('.contacts.raw.jsonl').write_text(raw, encoding='utf-8')
            if intervention:
                report_path.with_suffix('.external-interventions.jsonl').write_text('{}\n', encoding='utf-8')
            with patch.object(sys, 'argv', ['finalize_report.py', '--report', str(report_path)]), redirect_stdout(StringIO()):
                finalize_report.main()
            result = json.loads(report_path.read_text(encoding='utf-8'))
            assert result['local_score'] == expected, (name, result['local_score'], expected)
            assert result['score_eligible'] == (expected is not None), name
            assert result['collision_free_proof'], name
            if expected is None:
                assert result['score_components'] is None, name
            observed.append(dict(case=name, expected_local_score=expected,
                                 actual_local_score=result['local_score'],
                                 eligible=result['score_eligible'], passed=True))
    evidence = dict(scope='Synthetic finalizer policy and raw-contact replay check; no navigation score',
                    cases_passed=len(observed), cases=observed)
    Path(__file__).with_name('finalizer-check.json').write_text(
        json.dumps(evidence, ensure_ascii=False, indent=2) + '\n', encoding='utf-8', newline='\n')
    print(json.dumps(dict(cases_passed=len(observed), total_cases=len(cases))))


if __name__ == '__main__':
    main()
