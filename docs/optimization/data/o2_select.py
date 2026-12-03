"""Apply the pre-declared O2 selection rule to the 9 tuning studies (seeds 0-19 only).

Rule (plan "Quy tắc khai báo trước", fixed before results were seen):
a configuration QUALIFIES when, in EVERY world, (1) the enhanced_clearance feasibility
rate >= enhanced, and (2) the median length of enhanced_clearance on seeds where both
enhanced_clearance and enhanced are feasible <= 1.10 x the median length of enhanced on
those same seeds. Among qualifying configurations pick the highest mean over worlds of
the median enhanced_clearance ``min_slack_m`` (on its feasible seeds); differences
< 0.01 m are ties, broken by smaller lambda, then smaller d_safe.

Usage: python3 docs/optimization/data/o2_select.py runs/stats_*_O2_tune_* --csv OUT.csv
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np


def load(directory):
    config = json.loads((directory / 'config.json').read_text())['identity']
    rows = list(csv.DictReader((directory / 'results.csv').open()))
    rows = [r for r in rows if 0 <= int(r['seed']) <= 19]
    return config, rows


def evaluate(directory):
    ident, rows = load(directory)
    out = dict(study=str(directory), d_safe=ident['d_safe'], lam=ident['lam'], qualifies=True, reasons=[])
    slacks = []
    for world in ident['worlds']:
        by = {(r['algorithm'], int(r['seed'])): r for r in rows if r['world'] == world}
        seeds = sorted({s for (_, s) in by})
        ok = {a: {s for s in seeds if by[(a, s)]['feasible'] == 'True'} for a in ('enhanced', 'enhanced_clearance')}
        rate_e, rate_c = len(ok['enhanced']) / len(seeds), len(ok['enhanced_clearance']) / len(seeds)
        both = sorted(ok['enhanced'] & ok['enhanced_clearance'])
        len_e = float(np.median([float(by[('enhanced', s)]['length_m']) for s in both])) if both else float('nan')
        len_c = float(np.median([float(by[('enhanced_clearance', s)]['length_m']) for s in both])) if both else float('nan')
        slack = float(np.median([float(by[('enhanced_clearance', s)]['min_slack_m'])
                                 for s in sorted(ok['enhanced_clearance'])])) if ok['enhanced_clearance'] else float('nan')
        slack_e = float(np.median([float(by[('enhanced', s)]['min_slack_m']) for s in sorted(ok['enhanced'])]))
        ratio = len_c / len_e if both else float('nan')
        out.update({f'{world}_n': len(seeds), f'{world}_feasible_enh': rate_e, f'{world}_feasible_clr': rate_c,
                    f'{world}_n_both': len(both), f'{world}_len_enh': len_e, f'{world}_len_clr': len_c,
                    f'{world}_len_ratio': ratio, f'{world}_slack_enh': slack_e, f'{world}_slack_clr': slack})
        if rate_c < rate_e:
            out['qualifies'] = False
            out['reasons'].append(f'{world}: feasibility {rate_c:.2f} < enhanced {rate_e:.2f}')
        if not both or not ratio <= 1.10:
            out['qualifies'] = False
            out['reasons'].append(f'{world}: length ratio {ratio:.4f} > 1.10')
        slacks.append(slack)
    out['mean_slack_clr'] = float(np.mean(slacks))
    out['reasons'] = '; '.join(out['reasons']) or 'all worlds pass'
    return out


def choose(results):
    qualified = [r for r in results if r['qualifies']]
    if not qualified:
        return None
    best = max(r['mean_slack_clr'] for r in qualified)
    tied = [r for r in qualified if best - r['mean_slack_clr'] < 0.01]
    return sorted(tied, key=lambda r: (r['lam'], r['d_safe']))[0]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('studies', nargs='+', type=Path)
    parser.add_argument('--csv', type=Path, required=True)
    args = parser.parse_args()
    results = sorted((evaluate(d) for d in args.studies), key=lambda r: (r['d_safe'], r['lam']))
    with args.csv.open('x', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=list(results[0]))
        writer.writeheader()
        writer.writerows(results)
    for r in results:
        print(f"d_safe={r['d_safe']} lam={r['lam']} qualifies={r['qualifies']} mean_slack={r['mean_slack_clr']:.4f} :: {r['reasons']}")
    chosen = choose(results)
    print('SELECTED:', 'none' if chosen is None else f"d_safe={chosen['d_safe']} lam={chosen['lam']}")
    return 0 if chosen else 3


if __name__ == '__main__':
    raise SystemExit(main())
