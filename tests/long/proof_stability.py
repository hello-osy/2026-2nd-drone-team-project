"""Proof stability (brittleness): verify every proof many times with different random seeds.

A robust proof verifies for every seed with similar solver effort. A proof that sometimes
fails, or whose resource use varies a lot, can break after an unrelated edit or Dafny update.

  python tests/long/proof_stability.py [--mutations 300] [--seed 7] [--cores 2]
"""
import argparse
import csv
import json
import os
import statistics
import subprocess
import time
from collections import defaultdict
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
CORE = REPO / 'safety_critical_dafny_supported' / 'common' / 'src' / 'pd_core'
DAFNY = os.environ.get('DAFNY', str(Path.home() / '.local/dafny-4.11.0/dafny/dafny'))


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--mutations', type=int, default=300)
    ap.add_argument('--seed', type=int, default=7)
    ap.add_argument('--cores', default='2')
    ap.add_argument('--vc-limit', default='120',
                    help='seconds per proof batch; a timeout counts as a failure')
    ap.add_argument('--out', default=str(REPO / 'logs' / 'experiments' / 'proof_stability'))
    args = ap.parse_args()
    out = Path(args.out).resolve()
    out.mkdir(parents=True, exist_ok=True)
    log = out / 'results.csv'
    files = sorted(p.name for p in CORE.glob('*.dfy'))
    t0 = time.monotonic()
    r = subprocess.run([DAFNY, 'measure-complexity', *files, '--mutations', str(args.mutations),
                        '--random-seed', str(args.seed), '--cores', args.cores,
                        '--verification-time-limit', args.vc_limit,
                        '--log-format', f'csv;LogFileName={log}'],
                       cwd=CORE, capture_output=True, text=True)
    secs = round(time.monotonic() - t0)
    (out / 'dafny.out').write_text(r.stdout + r.stderr)
    stats = defaultdict(lambda: {'runs': 0, 'fail': 0, 'res': [], 'ms': []})
    with log.open() as f:
        for row in csv.DictReader(f):
            name = row['TestResult.DisplayName'].split(' (')[0]
            s = stats[name]
            s['runs'] += 1
            s['fail'] += row['TestResult.Outcome'] != 'Passed'
            s['res'].append(int(row['TestResult.ResourceCount']))
            s['ms'].append(float(row.get('TestResult.Duration', '0').split(':')[-1] or 0) * 1000)
    rows = []
    for name, s in stats.items():
        mean = statistics.mean(s['res'])
        cv = statistics.pstdev(s['res']) / mean if mean else 0
        rows.append({'proof': name, 'runs': s['runs'], 'failures': s['fail'],
                     'res_min': min(s['res']), 'res_max': max(s['res']), 'res_cv': round(cv, 3)})
    rows.sort(key=lambda x: (-x['failures'], -x['res_cv']))
    (out / 'summary.json').write_text(json.dumps(rows, indent=1))
    bad = [x for x in rows if x['failures']]
    shaky = [x for x in rows if x['res_cv'] > 0.3]
    md = ['# Proof stability', '',
          f'{args.mutations} random seeds per proof (first seed {args.seed}), {secs} s, '
          f'dafny exit {r.returncode}.', '',
          f'- proof batches: {len(rows)}', f'- batches that failed for some seed: {len(bad)}',
          f'- batches with resource variation > 30 %: {len(shaky)}', '',
          '| proof batch | runs | failures | resource min..max | variation |', '|---|---|---|---|---|']
    md += [f'| `{x["proof"]}` | {x["runs"]} | {x["failures"]} | {x["res_min"]}..{x["res_max"]} '
           f'| {x["res_cv"]:.0%} |' for x in rows[:40]]
    (out / 'summary.md').write_text('\n'.join(md) + '\n')
    print('\n'.join(md[:8]))


if __name__ == '__main__':
    main()
