"""Multi-seed planner study (O1/O2): runs the PSO planner directly, no Gazebo.

One CSV row per world x scenario x algorithm x seed, written and flushed right
after each run so an interrupted study can be continued with ``--resume DIR``.
Scenario geometry, jitter and the planning budget come from
``config/research_worlds.json``; ``--swarm``/``--iterations`` overrides are marked
``non_manifest_budget: true``.

Pre-declared reporting rules (docs/superpowers/plans/2026-12-03-pso-optimization.md):
seeds 0-19 are for tuning only; conclusions use seeds 20-49; the manifest seed is
also reported separately. Primary metrics: (a) feasibility rate (raw route free of
the inflated envelope), (b) length on seeds where both compared algorithms are
feasible. Everything else is exploratory.
"""
import argparse
import csv
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from pso_flight_demo.geometry import inset_environment  # noqa: E402
from pso_flight_demo.path_metrics import summarize  # noqa: E402
from pso_flight_demo.path_simplify import simplify_path  # noqa: E402
from pso_flight_demo.planner import PlannerConfig, run  # noqa: E402
from pso_flight_demo.sdf_world import load_sdf  # noqa: E402
from pso_flight_demo.study_stats import bootstrap_ci, paired_wilcoxon  # noqa: E402

MANIFEST = ROOT / 'config/research_worlds.json'
WORLDS = ['warehouse', 'obstacle', 'random8']
ALGORITHMS = {'standard': 'baseline', 'enhanced': 'enhanced', 'enhanced_clearance': 'enhanced_clearance'}
COLUMNS = ['world', 'scenario', 'algorithm', 'seed', 'feasible', 'length_m', 'fitness',
           'convergence_iteration', 'fitness_evaluations', 'planning_time_s', 'min_slack_m',
           'waypoints', 'turn_count', 'max_turn_deg', 'total_turn_deg']
S_COLUMNS = ['s_length_m', 's_waypoints', 's_turn_count', 's_total_turn_deg', 's_min_slack_m', 's_changed']
TUNING, CONCLUSION = range(0, 20), range(20, 50)
EXTENSION_NOTE = 'enhanced_clearance: mở rộng, không thuộc bản tái hiện luận văn'


def parse_seeds(tokens):
    seeds = []
    for token in tokens:
        for part in str(token).split(','):
            if '-' in part:
                low, high = part.split('-', 1)
                low, high = int(low), int(high)
                if high < low:
                    raise ValueError(f'Empty seed range {part}')
                seeds.extend(range(low, high + 1))
            elif part:
                seeds.append(int(part))
    if any(s < 0 for s in seeds):
        raise ValueError('Seeds must be non-negative')
    return list(dict.fromkeys(seeds))


def git_commit():
    try:
        return subprocess.run(['git', 'rev-parse', 'HEAD'], cwd=ROOT, capture_output=True,
                              text=True, check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return None


def build_identity(args, data, manifest_bytes):
    worlds = [w for w in data['worlds'] if args.worlds in ('all', w['id'])]
    budgets, non_manifest = {}, False
    for world in worlds:
        scenario = world['scenarios'][args.scenario]
        budget = dict(scenario.get('planning_budget', data['planning_budget']))
        for key, value in (('swarm', args.swarm), ('iterations', args.iterations)):
            if value is not None and value != budget[key]:
                budget[key], non_manifest = value, True
        budgets[world['id']] = budget
    if 'enhanced_clearance' in args.algorithms and (args.d_safe is None or args.lam is None):
        raise ValueError('enhanced_clearance requires --d-safe and --lam')
    identity = dict(worlds=[w['id'] for w in worlds], scenario=args.scenario, algorithms=list(args.algorithms),
                    seeds=parse_seeds(args.seeds), budgets=budgets, non_manifest_budget=non_manifest,
                    d_safe=args.d_safe, lam=args.lam,
                    manifest_sha256=hashlib.sha256(manifest_bytes).hexdigest())
    if args.simplify:
        identity['simplify'] = True
    if args.bounds_inset:
        identity['bounds_inset'] = args.bounds_inset  # absent when 0: older studies stay resumable
    return identity, worlds


def columns(identity):
    return COLUMNS + (S_COLUMNS if identity.get('simplify') else [])


def planner_config(budget, scenario, algorithm, identity):
    extra = {}
    if algorithm == 'enhanced_clearance':
        extra = dict(d_safe=identity['d_safe'], clearance_weight=identity['lam'])
    return PlannerConfig(swarm=budget['swarm'], iterations=budget['iterations'],
                         n_waypoints=budget['internal_waypoints'], jitter=scenario['jitter'], **extra)


def fmt_value(value):
    if isinstance(value, bool):
        return str(value)
    if isinstance(value, float):
        return repr(value)
    return str(value)


def read_rows(path, expected=None):
    with path.open(newline='') as f:
        reader = csv.reader(f)
        header = next(reader, None)
        if header not in (COLUMNS, COLUMNS + S_COLUMNS) or (expected is not None and header != expected):
            raise ValueError(f'Unexpected results.csv header: {header}')
        return [dict(zip(header, r)) for r in reader if len(r) == len(header)]


def key_of(row):
    return (row['world'], row['scenario'], row['algorithm'], int(row['seed']))


def drop_partial_line(path):
    """An interrupted write may leave a final line without newline; remove it."""
    raw = path.read_bytes()
    if raw and not raw.endswith(b'\n'):
        cut = raw.rfind(b'\n') + 1
        print(f'resume: dropping incomplete final line ({len(raw) - cut} bytes)', flush=True)
        path.write_bytes(raw[:cut])


# ---------------------------------------------------------------- report

def as_float(row, name):
    value = row.get(name, '')
    try:
        return float(value)
    except (TypeError, ValueError):
        return math.nan


def feasible(row):
    return row['feasible'] == 'True'


def f3(value):
    return '—' if value is None or (isinstance(value, float) and math.isnan(value)) else f'{value:.3f}'


def med_ci(values):
    values = np.asarray(values, float)
    values = values[~np.isnan(values)]
    if not len(values):
        return '— (n=0)'
    low, high = bootstrap_ci(values)
    return f'{np.median(values):.3f} [{low:.3f}, {high:.3f}] (n={len(values)})'


def p_text(result):
    if result['p_value'] is None:
        return f'n={result["n"]}, không kiểm định (n<6 hoặc mọi hiệu = 0)'
    return f'n={result["n"]}, W={result["statistic"]:.1f}, p={result["p_value"]:.4g}'


def section(lines, rows, worlds, algorithms, seeds, title):
    lines += [f'## {title}', '']
    for world in worlds:
        by = {(r['algorithm'], int(r['seed'])): r for r in rows if r['world'] == world and int(r['seed']) in seeds}
        present = sorted({s for (_, s) in by})
        lines += [f'### {world} (seed có dữ liệu: {len(present)})', '']
        if not present:
            lines += ['Chưa có dữ liệu.', '']
            continue
        common = [s for s in present if all((a, s) in by and feasible(by[(a, s)]) for a in algorithms)]
        lines += ['**Chỉ số chính.** (a) tỉ lệ khả thi; (b) độ dài trên seed mọi thuật toán đều khả thi '
                  f'(n={len(common)}): trung vị [CI 95% bootstrap].', '',
                  '| thuật toán | khả thi | (b) độ dài m |', '|---|---|---|']
        for a in algorithms:
            runs = [by[(a, s)] for s in present if (a, s) in by]
            ok = sum(feasible(r) for r in runs)
            rate = f'{ok}/{len(runs)} ({ok / len(runs):.0%})' if runs else '—'
            lines.append(f'| {a} | {rate} | {med_ci([as_float(by[(a, s)], "length_m") for s in common])} |')
        lines += ['', '**Wilcoxon theo cặp (thăm dò về p; độ dài là chỉ số chính b)** trên seed cả hai cùng khả thi:', '',
                  '| cặp | chỉ số | trung vị A | trung vị B | kiểm định |', '|---|---|---|---|---|']
        for i, a in enumerate(algorithms):
            for b in algorithms[i + 1:]:
                both = [s for s in present if (a, s) in by and (b, s) in by
                        and feasible(by[(a, s)]) and feasible(by[(b, s)])]
                for metric in ('length_m', 'min_slack_m'):
                    xa = [as_float(by[(a, s)], metric) for s in both]
                    xb = [as_float(by[(b, s)], metric) for s in both]
                    ma = f3(float(np.median(xa))) if xa else '—'
                    mb = f3(float(np.median(xb))) if xb else '—'
                    lines.append(f'| {a} vs {b} | {metric} | {ma} | {mb} | {p_text(paired_wilcoxon(xa, xb))} |')
        lines += ['', '**Thăm dò** (trung vị [CI 95%]; `min_slack_m` chỉ trên seed khả thi của chính thuật toán; '
                  'các cột khác trên mọi seed):', '',
                  '| thuật toán | min_slack_m | turn_count | total_turn_deg | convergence_iteration | planning_time_s |',
                  '|---|---|---|---|---|---|']
        for a in algorithms:
            runs = [by[(a, s)] for s in present if (a, s) in by]
            ok = [r for r in runs if feasible(r)]
            cells = [med_ci([as_float(r, 'min_slack_m') for r in ok])]
            cells += [med_ci([as_float(r, m) for r in runs])
                      for m in ('turn_count', 'total_turn_deg', 'convergence_iteration', 'planning_time_s')]
            lines.append(f'| {a} | ' + ' | '.join(cells) + ' |')
        lines.append('')


def simplify_section(lines, rows, worlds, algorithms):
    lines += ['## O3a: đường rút gọn có chứng nhận, seed 20–49', '',
              'Trước → sau, trung vị [CI 95%] trên seed khả thi của thuật toán (đường gốc va chạm thì không rút gọn).', '',
              '| world | thuật toán | changed | length_m | waypoints | turn_count | total_turn_deg | min_slack_m |',
              '|---|---|---|---|---|---|---|---|']
    pairs = [('length_m', 's_length_m'), ('waypoints', 's_waypoints'), ('turn_count', 's_turn_count'),
             ('total_turn_deg', 's_total_turn_deg'), ('min_slack_m', 's_min_slack_m')]
    for world in worlds:
        for a in algorithms:
            ok = [r for r in rows if r['world'] == world and r['algorithm'] == a
                  and int(r['seed']) in CONCLUSION and feasible(r)]
            changed = sum(r['s_changed'] == 'True' for r in ok)
            cells = [f'{med_ci([as_float(r, b) for r in ok])} → {med_ci([as_float(r, s) for r in ok])}'
                     for b, s in pairs]
            lines.append(f'| {world} | {a} | {changed}/{len(ok)} | ' + ' | '.join(cells) + ' |')
    lines.append('')


def write_report(out, config, rows):
    ident = config['identity']
    algorithms, worlds = ident['algorithms'], ident['worlds']
    lines = ['# Báo cáo nghiên cứu nhiều seed', '',
             f'- Thư mục: `{out}`', f'- Git commit: `{config["git_commit"]}`',
             f'- Manifest sha256: `{ident["manifest_sha256"]}`',
             f'- Kịch bản: `{ident["scenario"]}`; thuật toán: {", ".join(algorithms)}; '
             f'seed yêu cầu: {len(ident["seeds"])}; số dòng hiện có: {len(rows)}',
             f'- Ngân sách: {json.dumps(ident["budgets"], sort_keys=True)}',
             f'- non_manifest_budget: {str(ident["non_manifest_budget"]).lower()}',
             '- Khả thi = đường `raw` không chạm vùng phồng (radius + margin) và không ra ngoài biên.',
             '- `min_slack_m` = khoảng cách nhỏ nhất (lấy mẫu) tới AABB thật − (radius + margin).',
             '- Seed 0–19: tinh chỉnh; seed 20–49: kết luận. Nguồn số liệu: `results.csv` trong thư mục này.', '']
    if ident.get('d_safe') is not None:
        lines.insert(7, f'- d_safe = {ident["d_safe"]} m, λ = {ident["lam"]}')
    if 'enhanced_clearance' in algorithms:
        lines.insert(7, f'- {EXTENSION_NOTE}')
    section(lines, rows, worlds, algorithms, set(CONCLUSION), 'Seed 20–49 (kết luận)')
    section(lines, rows, worlds, algorithms, set(TUNING), 'Seed 0–19 (tinh chỉnh, không dùng để kết luận)')
    if rows and 's_length_m' in rows[0]:
        simplify_section(lines, rows, worlds, algorithms)
    lines += ['## Seed manifest (báo riêng)', '',
              '| world | seed | thuật toán | khả thi | length_m | min_slack_m | turn_count |', '|---|---|---|---|---|---|---|']
    for world in worlds:
        seed = config['manifest_seeds'][world]
        for r in rows:
            if r['world'] == world and int(r['seed']) == seed:
                lines.append(f'| {world} | {seed} | {r["algorithm"]} | {r["feasible"]} | {f3(as_float(r, "length_m"))} '
                             f'| {f3(as_float(r, "min_slack_m"))} | {r["turn_count"]} |')
    missing = [w for w in worlds if config['manifest_seeds'][w] not in ident['seeds']]
    if missing:
        lines.append(f'\nSeed manifest không nằm trong tập seed đã chạy cho: {", ".join(missing)}.')
    (out / 'report.md').write_text('\n'.join(lines) + '\n')


# ---------------------------------------------------------------- main

def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--worlds', choices=['all', *WORLDS], default='all')
    parser.add_argument('--scenario', default='baseline')
    parser.add_argument('--algorithms', nargs='+', choices=list(ALGORITHMS), default=['standard', 'enhanced'])
    parser.add_argument('--seeds', nargs='+', required=True, help='e.g. 0-49, or 20-49 42')
    parser.add_argument('--output-root', type=Path, default=ROOT / 'runs')
    parser.add_argument('--label', default='study')
    parser.add_argument('--d-safe', type=float)
    parser.add_argument('--lam', type=float)
    parser.add_argument('--swarm', type=int)
    parser.add_argument('--iterations', type=int)
    parser.add_argument('--max-runs', type=int)
    parser.add_argument('--resume', type=Path)
    parser.add_argument('--bounds-inset', type=float, default=0.0, metavar='M',
                        help='Plan (and judge feasibility) inside scenario bounds shrunk by M m per side')
    parser.add_argument('--simplify', action='store_true',
                        help='Also certify-simplify each raw route (O3a); d_floor = --d-safe if given, else 0')
    args = parser.parse_args(argv)
    args.algorithms = list(dict.fromkeys(args.algorithms))
    manifest_bytes = MANIFEST.read_bytes()
    data = json.loads(manifest_bytes)
    try:
        identity, worlds = build_identity(args, data, manifest_bytes)
    except (ValueError, KeyError) as exc:
        parser.error(str(exc))
    manifest_seeds = {w['id']: w['scenarios'][args.scenario]['seed'] for w in worlds}

    if args.resume:
        out = args.resume.resolve()
        config = json.loads((out / 'config.json').read_text())
        if config['identity'] != identity:
            diff = sorted(k for k in identity if config['identity'].get(k) != identity[k])
            print(f'refusing --resume: configuration differs in {diff}', file=sys.stderr)
            return 2
        if config.get('git_commit') != git_commit():
            print(f'warning: resuming at commit {git_commit()} (study began at {config.get("git_commit")})',
                  file=sys.stderr)
        drop_partial_line(out / 'results.csv')
        done = {key_of(r) for r in read_rows(out / 'results.csv', columns(identity))}
    else:
        stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
        out = (args.output_root / f'stats_{stamp}_{args.label}').resolve()
        out.mkdir(parents=True, exist_ok=False)
        config = dict(identity=identity, git_commit=git_commit(), manifest=str(MANIFEST),
                      manifest_sha256=identity['manifest_sha256'],
                      manifest_seeds=manifest_seeds, created_utc=stamp, command=sys.argv,
                      non_manifest_budget=identity['non_manifest_budget'],
                      notes=[EXTENSION_NOTE] if 'enhanced_clearance' in identity['algorithms'] else [])
        (out / 'config.json').write_text(json.dumps(config, indent=2) + '\n')
        with (out / 'results.csv').open('x', newline='') as f:
            csv.writer(f).writerow(columns(identity))
        done = set()
    print(f'study directory: {out}', flush=True)

    executed = 0
    with (out / 'results.csv').open('a', newline='') as f:
        writer = csv.writer(f)
        for world in worlds:
            scenario = world['scenarios'][args.scenario]
            loaded = load_sdf(ROOT / world['sdf'])
            safety = world['safety']
            env = inset_environment(loaded.environment(scenario['start'], scenario['goal'], safety['radius_m'],
                                                       safety['margin_m'], scenario.get('bounds')),
                                    identity.get('bounds_inset', 0.0))
            budget = identity['budgets'][world['id']]
            for seed in identity['seeds']:
                for name in identity['algorithms']:
                    if (world['id'], args.scenario, name, seed) in done:
                        continue
                    if args.max_runs is not None and executed >= args.max_runs:
                        break
                    config_obj = planner_config(budget, scenario, ALGORITHMS[name], identity)
                    began = time.perf_counter()
                    plan = run(env, scenario['start'], scenario['goal'], env.lower, env.upper,
                               ALGORITHMS[name], seed, config_obj)
                    elapsed = time.perf_counter() - began
                    metrics = summarize(env, plan.path)
                    row = [world['id'], args.scenario, name, seed, not bool(env.collision_mask(plan.path)[0]),
                           float(plan.raw_length), float(plan.fitness), int(plan.convergence_iteration),
                           int(plan.fitness_evaluations), elapsed, metrics['min_slack_m'], metrics['waypoints'],
                           metrics['turn_count'], metrics['max_turn_deg'], metrics['total_turn_deg']]
                    if identity.get('simplify'):
                        simple = simplify_path(env, plan.path, d_floor=identity['d_safe'] or 0.0)
                        s_metrics = summarize(env, simple.path)
                        row += [s_metrics['length_m'], s_metrics['waypoints'], s_metrics['turn_count'],
                                s_metrics['total_turn_deg'], s_metrics['min_slack_m'], simple.changed]
                    writer.writerow([fmt_value(v) for v in row])
                    f.flush()
                    executed += 1
                    print(f'{world["id"]} {name} seed={seed} feasible={row[4]} length={row[5]:.3f} '
                          f'slack={row[10]:.3f} t={elapsed:.2f}s', flush=True)
    write_report(out, config, read_rows(out / 'results.csv'))
    print(f'wrote {executed} new rows; report: {out / "report.md"}', flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
