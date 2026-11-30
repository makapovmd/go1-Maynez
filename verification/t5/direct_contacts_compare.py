"""Compare independent in-process physics forces with legacy transport frames."""
import argparse
from collections import defaultdict
import hashlib
import json
import math
from pathlib import Path


def frames(path):
    rows = {}
    duplicates = 0
    for line in path.read_text().splitlines():
        row = json.loads(line)
        stamp = round(row['t'], 9)
        if stamp in rows:
            duplicates += 1
        rows[stamp] = row
    return rows, duplicates


def forces(row):
    result = defaultdict(float)
    for pair, stamp, force in row['f']:
        if not math.isfinite(force) or force < 0 or abs(row['t'] - stamp) > 1e-9:
            raise ValueError('Invalid force or contact time')
        result[pair] += force
    return dict(result)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--direct', type=Path, required=True)
    parser.add_argument('--transport', type=Path, required=True)
    parser.add_argument('--report', type=Path, required=True)
    parser.add_argument('--minimum-duration', type=float, default=3.0)
    args = parser.parse_args()
    direct, direct_duplicates = frames(args.direct)
    transport, transport_duplicates = frames(args.transport)
    common = sorted(direct.keys() & transport.keys())
    if not common:
        raise ValueError('No overlapping contact frames')
    start, end = common[0], common[-1]
    missing_transport = sorted(t for t in direct if start <= t <= end and t not in transport)
    missing_direct = sorted(t for t in transport if start <= t <= end and t not in direct)
    mismatches = []
    max_abs_error = 0.0
    forbidden_samples = 0
    for stamp in common:
        a, b = forces(direct[stamp]), forces(transport[stamp])
        forbidden_samples += len(a)
        errors = {pair: abs(a.get(pair, 0) - b.get(pair, 0)) for pair in a.keys() | b.keys()}
        max_abs_error = max(max_abs_error, max(errors.values(), default=0.0))
        if (a.keys() != b.keys() or any(
                not math.isclose(a.get(pair, 0), b.get(pair, 0), rel_tol=1e-9, abs_tol=1e-6)
                for pair in errors) or any(
                    abs(direct[stamp].get(field, -1) - transport[stamp].get(field, -1)) > 1e-9
                    for field in ('ct_min', 'ct_max'))):
            mismatches.append(dict(t=stamp, direct=a, transport=b))
    report = dict(
        direct_file=str(args.direct.resolve()), transport_file=str(args.transport.resolve()),
        direct_sha256=hashlib.sha256(args.direct.read_bytes()).hexdigest(),
        transport_sha256=hashlib.sha256(args.transport.read_bytes()).hexdigest(),
        overlap_start_s=start, overlap_end_s=end, overlap_duration_s=end-start,
        common_frames=len(common), forbidden_pair_samples_compared=forbidden_samples,
        direct_duplicate_frames=direct_duplicates, transport_duplicate_frames=transport_duplicates,
        missing_transport_frames=len(missing_transport), missing_direct_frames=len(missing_direct),
        max_abs_force_error_n=max_abs_error, mismatch_count=len(mismatches),
        mismatch_examples=mismatches[:10],
        agreement=(end-start >= args.minimum_duration - 1e-9
                   and not missing_transport and not missing_direct and not mismatches
                   and not direct_duplicates and not transport_duplicates),
    )
    args.report.write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))
    if not report['agreement']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
