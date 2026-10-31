"""Measure every control-v3 candidate against control-v2 with objectpilot.evaluate.

The PID baseline (starting gains and configs/pid_gains_tuned.json) runs on the validation
seeds 30000-30099 and the development seeds 20000-20029 under each behavior variant; the
full-forward stress probe runs under the supervisor variants. Every run is a plain
`python -m objectpilot.evaluate` invocation whose summary.json and episodes.csv are copied
into the evidence folder, and comparison.json / comparison.md aggregate them. The control-v2
variant is checked episode by episode against the committed control-v2 evidence. The
reserved final test seeds 50000-50099 are never requested.

Run from the repository root with the project environment:
    python scripts/control_v3_matrix.py --runs runs/control-v3
"""
import argparse
import csv
import json
import os
import shutil
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
EVIDENCE = ROOT/'docs/evidence/control-v3-proposal'
CANONICAL = ROOT/'configs/wall_approach.json'
NEAR_ENTRY = EVIDENCE/'config-near-entry-1.00.json'
TUNED = ROOT/'configs/pid_gains_tuned.json'

# Variant name -> (description, evaluate flags, configuration file). The flags switch
# control-v3 changes off relative to the control-v3 defaults, so each variant names the
# changes that stay on.
VARIANTS = {
    'v2': ('control-v2 behavior: every change off', ['--control-v2'], CANONICAL),
    'hold': ('hold bridges gaps shorter than frame_stale_s',
             ['--coast-frames', '0', '--release-margin', '0', '--no-stand-off-cap'], CANONICAL),
    'coast1': ('lock coasts one empty frame',
               ['--no-hold-bridge', '--release-margin', '0', '--no-stand-off-cap'], CANONICAL),
    'coast2': ('lock coasts two empty frames',
               ['--no-hold-bridge', '--coast-frames', '2', '--release-margin', '0', '--no-stand-off-cap'], CANONICAL),
    'hold-coast1': ('hold bridging and one-frame coast (finding 1 candidate)',
                    ['--release-margin', '0', '--no-stand-off-cap'], CANONICAL),
    'hold-coast2': ('hold bridging and two-frame coast',
                    ['--coast-frames', '2', '--release-margin', '0', '--no-stand-off-cap'], CANONICAL),
    'latch': ('front_clearance_stop latched until minimum + 0.05 m',
              ['--no-hold-bridge', '--coast-frames', '0', '--no-stand-off-cap'], CANONICAL),
    'cap': ('no forward command below the stand-off',
            ['--no-hold-bridge', '--coast-frames', '0', '--release-margin', '0'], CANONICAL),
    'latch-cap': ('latched stop and stand-off cap (finding 3 candidate)',
                  ['--no-hold-bridge', '--coast-frames', '0'], CANONICAL),
    'near1.00': ('control-v2 behavior with near_entry_m 1.00 (finding 2, configuration only)',
                 ['--control-v2'], NEAR_ENTRY),
    'v3': ('control-v3: hold bridging, one-frame coast, latched stop, stand-off cap', [], CANONICAL),
    'v3-coast2': ('control-v3 with a two-frame coast', ['--coast-frames', '2'], CANONICAL),
    'v3-near1.00': ('control-v3 with near_entry_m 1.00', [], NEAR_ENTRY),
}
PROBE_VARIANTS = ('v2', 'latch', 'cap', 'latch-cap', 'v3')
SEED_SETS = {'validation': (30000, 100), 'development': (20000, 30)}
GAINS = {'starting': None, 'tuned': TUNED}
PUBLISHED_V2 = {
    ('validation', 'starting'): ROOT/'docs/evidence/control-v2/tuning/validation-pid-starting-episodes.csv',
    ('validation', 'tuned'): ROOT/'docs/evidence/control-v2/tuning/validation-pid-tuned-episodes.csv',
    ('development', 'starting'): ROOT/'docs/evidence/control-v2/pid-episodes.csv',
    ('development', 'tuned'): ROOT/'docs/evidence/control-v2/tuning/development-pid-tuned-episodes.csv',
}


def relative(path):
    """Repository-relative POSIX path, so evidence reads the same on every platform."""
    return Path(path).resolve().relative_to(ROOT).as_posix()


def jobs():
    for seed_set, (seed, episodes) in SEED_SETS.items():
        for gains, gains_file in GAINS.items():
            for variant in VARIANTS:
                yield dict(group=seed_set, name=f'{gains}-{variant}', seed_set=seed_set, gains=gains,
                           variant=variant, seed=seed, episodes=episodes, gains_file=gains_file, probe=None)
        for variant in PROBE_VARIANTS:
            yield dict(group='probe', name=f'{seed_set}-{variant}', seed_set=seed_set, gains='starting',
                       variant=variant, seed=seed, episodes=episodes, gains_file=None, probe='full-forward')


def run_job(job, runs):
    out = runs/job['group']/job['name']
    description, flags, config = VARIANTS[job['variant']]
    command = [sys.executable, '-m', 'objectpilot.evaluate', '--config', relative(config), '--episodes', str(job['episodes']),
               '--seed', str(job['seed']), '--out', str(out.resolve()), *flags]
    if job['gains_file']:
        command += ['--gains', relative(job['gains_file'])]
    if job['probe']:
        command += ['--probe', job['probe']]
    started = time.perf_counter()
    result = subprocess.run(command, cwd=ROOT, capture_output=True, text=True)
    if result.returncode != 0:
        raise RuntimeError(f"{job['name']} failed:\n{result.stderr}")
    return job, out, time.perf_counter()-started


def read_rows(path):
    with path.open(encoding='utf-8', newline='') as f:
        return list(csv.DictReader(f))


def reproduces(rows, published):
    if len(rows) != len(published):
        return False
    return all(a['seed'] == b['seed'] and a['outcome'] == b['outcome']
               and abs(float(a['time_s'])-float(b['time_s'])) < 1e-9
               and abs(float(a['final_clearance_m'])-float(b['final_clearance_m'])) < 1e-9
               for a, b in zip(rows, published))


def table(records, group):
    lines = ['| Variant | Gains | Success | 95% Wilson | Violations | Outcomes | Censored mean time | Successful mean time '
             '| Final distance error | Lowest clearance | Hold resets / episode | Gaps bridged / episode |',
             '|---|---|---:|---|---:|---|---:|---:|---:|---:|---:|---:|']
    for r in records:
        if r['group'] != group:
            continue
        s = r['summary']
        low, high = s['success_95pct_wilson']
        outcomes = ', '.join(f'{k} {v}' for k, v in s['outcomes'].items() if k != 'success') or 'none'
        success_time = f"{s['mean_success_time_s']:.2f} s" if s['mean_success_time_s'] is not None else 'n/a'
        lines.append(f"| {r['variant']} | {r['gains']} | {s['successes']}/{s['episodes']} | {100*low:.1f}–{100*high:.1f}% "
                     f"| {s['minimum_distance_violations']} | {outcomes} | {s['mean_time_censored_s']:.2f} s | {success_time} "
                     f"| {s['mean_final_distance_error_m']:.3f} m | {s['minimum_clearance_m']:.3f} m "
                     f"| {s['hold_resets_per_episode']:.2f} | {s['hold_gaps_bridged_per_episode']:.2f} |")
    return '\n'.join(lines)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--runs', default='runs/control-v3', help='New directory for the raw evaluate outputs')
    p.add_argument('--evidence', default=str(EVIDENCE), help='Evidence folder receiving the copies and tables')
    p.add_argument('--workers', type=int, default=max(1, min(8, os.cpu_count() or 1)))
    a = p.parse_args(argv)
    runs = Path(a.runs)
    runs.mkdir(parents=True, exist_ok=False)
    evidence = Path(a.evidence)
    evidence.mkdir(parents=True, exist_ok=True)
    started = time.perf_counter()
    with ThreadPoolExecutor(max_workers=a.workers) as pool:
        finished = list(pool.map(lambda job: run_job(job, runs), jobs()))
    records = []
    for job, out, elapsed in finished:
        summary = json.loads((out/'summary.json').read_text(encoding='utf-8'))
        rows = read_rows(out/'episodes.csv')
        summary['successes'] = sum(r['success'] == 'True' for r in rows)
        target = evidence/job['group']
        target.mkdir(exist_ok=True)
        shutil.copyfile(out/'summary.json', target/f"{job['name']}-summary.json")
        shutil.copyfile(out/'episodes.csv', target/f"{job['name']}-episodes.csv")
        record = dict(job, description=VARIANTS[job['variant']][0], config=relative(VARIANTS[job['variant']][2]),
                      gains_file=relative(job['gains_file']) if job['gains_file'] else None,
                      elapsed_s=round(elapsed, 1), summary=summary,
                      failed_seeds=[int(r['seed']) for r in rows if r['success'] != 'True'])
        if job['variant'] == 'v2' and not job['probe']:
            record['reproduces_control_v2_evidence'] = reproduces(rows, read_rows(PUBLISHED_V2[(job['seed_set'], job['gains'])]))
        records.append(record)
    records.sort(key=lambda r: (list(SEED_SETS).index(r['seed_set']) if r['group'] != 'probe' else 2,
                                list(GAINS).index(r['gains']), list(VARIANTS).index(r['variant'])))
    revision = subprocess.run(['git', 'rev-parse', 'HEAD'], capture_output=True, text=True, cwd=ROOT).stdout.strip()
    comparison = {'control_contract': records[0]['summary']['control_contract'], 'git_base': revision,
                  'elapsed_s': round(time.perf_counter()-started, 1), 'workers': a.workers,
                  'variants': {name: dict(description=d, flags=f, config=relative(c)) for name, (d, f, c) in VARIANTS.items()},
                  'evidence': 'synthetic sensor simulation; not flight results', 'runs': records}
    (evidence/'comparison.json').write_text(json.dumps(comparison, indent=2), encoding='utf-8')
    sections = ['# Control-v3 measurement matrix', '',
                f"Generated by `scripts/control_v3_matrix.py` at revision `{revision or 'unknown'}`; "
                'synthetic sensor simulation, not flight results. Censored mean time counts failed episodes at the 40 s limit.', '']
    for group, title in (('validation', 'Validation seeds 30000–30099, PID'), ('development', 'Development seeds 20000–20029, PID'),
                         ('probe', 'Full-forward stress probe (PID yaw)')):
        sections += [f'## {title}', '', table(records, group), '']
    checks = [f"- {r['seed_set']} / {r['gains']} gains: {'identical' if r['reproduces_control_v2_evidence'] else 'DIFFERENT'}"
              for r in records if 'reproduces_control_v2_evidence' in r]
    sections += ['## Control-v2 reproduction (variant v2 against the committed control-v2 episode files)', '', *checks, '']
    (evidence/'comparison.md').write_text('\n'.join(sections), encoding='utf-8')
    print('\n'.join(sections))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
