#!/usr/bin/env python3
"""Comparison of the three approach trees: straightforward (navigation test), iterative
(ApproachAruco) and stepwise (ApproachArucoStepwise).

  ros2 run bt_composer approach_test_summary.py [results.csv] \
      [--baseline ~/nav_test/results_calibrated.csv] [--n-per-id 5] [--latex]

Baseline: the navigation test runs written by navigation_test_run.py (report Table 3). The first
--n-per-id rows per marker ID are used (the Table 3 set); time = t_search + t_nav + t_center,
one navigate goal per run. The other rows come from approach_test_run.py.

Accuracy is measured against the true goal 1.5 m in front of the marker (Gazebo ground truth):
distance and |yaw error| to the goal, split into the range error along the marker normal
(+ = too far from the marker) and the lateral error across it. A run is successful when the tree
returned SUCCESS and the robot stands within 0.25 m / 0.25 rad of the true goal.
"""

import argparse
import csv
import math
import os
import statistics

LABELS = {
    'Straightforward': 'Straightforward (NavigationTest)',
    'ApproachAruco': 'Iterative (ApproachAruco)',
    'ApproachArucoStepwise': 'Stepwise (ApproachArucoStepwise)',
}
ORDER = ['Straightforward', 'ApproachAruco', 'ApproachArucoStepwise']


def num(row, key):
    v = row.get(key, '')
    try:
        return float(v) if v not in ('', None) else None
    except ValueError:
        return None


def flag(row, key):
    return str(row.get(key, '')) in ('1', 'True', 'true')


def add_derived(row):
    """Range and lateral error of the final pose relative to the marker normal."""
    mx, my = num(row, 'marker_x'), num(row, 'marker_y')
    gx, gy = num(row, 'goal_x'), num(row, 'goal_y')
    tx, ty = num(row, 'true_x'), num(row, 'true_y')
    row['range_err'] = row['lateral_err'] = None
    if None in (mx, my, gx, gy, tx, ty):
        return row
    d = math.hypot(gx - mx, gy - my)
    nx, ny = (gx - mx) / d, (gy - my) / d
    rx, ry = tx - mx, ty - my
    row['range_err'] = rx * nx + ry * ny - d
    row['lateral_err'] = -rx * ny + ry * nx
    return row


def load_baseline(path, n_per_id):
    with open(os.path.expanduser(path), newline='') as f:
        rows = list(csv.DictReader(f))
    picked, count = [], {}
    for r in rows:
        tid = r['target_id']
        if count.get(tid, 0) >= n_per_id:
            continue
        count[tid] = count.get(tid, 0) + 1
        times = [num(r, k) for k in ('t_search', 't_nav', 't_center')]
        r['tree'] = 'Straightforward'
        r['tree_ok'] = '1' if all(flag(r, k) for k in ('search_ok', 'nav_ok', 'center_ok')) else '0'
        r['t_total'] = sum(t for t in times if t is not None)
        r['n_nav_goals'] = 1 if r.get('nav_ok') not in ('', None) else 0
        r['n_spin_goals'] = None  # not recorded in the navigation test
        picked.append(add_derived(r))
    return picked


def load_runs(path):
    with open(os.path.expanduser(path), newline='') as f:
        return [add_derived(r) for r in csv.DictReader(f)]


def values(rows, key, absolute=False):
    out = []
    for r in rows:
        v = r.get(key) if isinstance(r.get(key), (int, float)) else num(r, key)
        if v is not None:
            out.append(abs(v) if absolute else v)
    return out


def ms(vals, digits=3):
    if not vals:
        return '-'
    sd = statistics.stdev(vals) if len(vals) > 1 else 0.0
    return f'{statistics.mean(vals):.{digits}f} ± {sd:.{digits}f}'


def stats(vals, digits=3):
    if not vals:
        return '-'
    return f'{ms(vals, digits)} (max {max(vals):.{digits}f}, n={len(vals)})'


def count(rows, key):
    return f'{sum(flag(r, key) for r in rows)}/{len(rows)}'


METRICS = [
    # label, function(rows) -> str
    ('Tree returned SUCCESS', lambda rs: count(rs, 'tree_ok')),
    ('Within 0.25 m / 0.25 rad (ground truth)', lambda rs: count(rs, 'success')),
    ('Collisions (LiDAR)', lambda rs: count(rs, 'collision')),
    ('Position error at goal [m]', lambda rs: ms(values(rs, 'dist_to_goal'), 2)),
    ('Range error, abs. [m]', lambda rs: ms(values(rs, 'range_err', True), 2)),
    ('Lateral error, abs. [m]', lambda rs: ms(values(rs, 'lateral_err', True), 2)),
    ('Orientation error, abs. [rad]', lambda rs: ms(values(rs, 'yaw_err', True), 2)),
    ('Duration [s]', lambda rs: ms(values(rs, 't_total'), 1)),
    ('Navigate goals per run', lambda rs: ms(values(rs, 'n_nav_goals'), 1)),
    ('Spin goals per run', lambda rs: ms(values(rs, 'n_spin_goals'), 1)),
]


def summarise(label, rows):
    print(f'\n## {label}: {len(rows)} runs')
    if not rows:
        return
    print(f'- tree returned SUCCESS:  {count(rows, "tree_ok")}')
    print(f'- within tolerance:       {count(rows, "success")}  (≤ 0.25 m and ≤ 0.25 rad, ground truth)')
    print(f'- collisions (LiDAR):     {count(rows, "collision")}')
    print(f'- distance to goal [m]:   {stats(values(rows, "dist_to_goal"))}')
    print(f'- range error [m]:        {stats(values(rows, "range_err"))}  (+ = too far)')
    print(f'- |lateral error| [m]:    {stats(values(rows, "lateral_err", True))}')
    print(f'- |yaw error| [rad]:      {stats(values(rows, "yaw_err", True))}')
    print(f'- localisation err [m]:   {stats(values(rows, "loc_err_xy"))}')
    print(f'- duration [s]:           {stats(values(rows, "t_total"), 1)}')
    print(f'- navigate goals:         {stats(values(rows, "n_nav_goals"), 1)}')
    print(f'- spin goals:             {stats(values(rows, "n_spin_goals"), 1)}')
    print(f'- min. LiDAR range [m]:   {stats(values(rows, "min_scan_range"), 2)}')


def comparison_table(groups, ids, latex):
    """One column per tree and marker ID (+ all)."""
    cols = []
    for tree in groups:
        for tid in ids + ['all']:
            rows = groups[tree] if tid == 'all' else [r for r in groups[tree] if r['target_id'] == tid]
            cols.append((tree, tid, rows))
    print()
    if latex:
        print('\\begin{tabular}{l' + 'c' * len(cols) + '}')
        print('\\hline')
        print(' & ' + ' & '.join(f'\\multicolumn{{{len(ids) + 1}}}{{c}}{{{LABELS[t].split(" (")[0]}}}'
                                 for t in groups) + ' \\\\')
        print(' & ' + ' & '.join(('All' if tid == 'all' else f'ID {tid}') + f' (n={len(rs)})'
                                 for _, tid, rs in cols) + ' \\\\')
        print('\\hline')
        for label, fn in METRICS:
            cells = [fn(rs).replace('±', '$\\pm$') for _, _, rs in cols]
            print(label.replace('|', '$|$').replace('_', '\\_') + ' & ' + ' & '.join(cells) + ' \\\\')
        print('\\hline')
        print('\\end{tabular}')
    else:
        print('| Metric | ' + ' | '.join(
            f'{LABELS[t].split(" (")[0]} {"all" if tid == "all" else "ID " + tid} (n={len(rs)})'
            for t, tid, rs in cols) + ' |')
        print('|---|' + '---|' * len(cols))
        for label, fn in METRICS:
            print(f'| {label} | ' + ' | '.join(fn(rs) for _, _, rs in cols) + ' |')


RUN_TABLE = [
    ('Tree', 'tree', None), ('Run', 'run', None), ('ID', 'target_id', None),
    ('OK', 'tree_ok', 'flag'), ('t [s]', 't_total', 1), ('nav', 'n_nav_goals', 0),
    ('spin', 'n_spin_goals', 0), ('d goal [m]', 'dist_to_goal', 3),
    ('range [m]', 'range_err', 3), ('lateral [m]', 'lateral_err', 3),
    ('yaw err [rad]', 'yaw_err', 3), ('min scan [m]', 'min_scan_range', 2),
    ('Success', 'success', 'flag'),
]


def cell(row, key, kind):
    if kind == 'flag':
        return 'yes' if flag(row, key) else 'no'
    if kind is None:
        v = row.get(key, '')
        return LABELS.get(v, v).split(' (')[0] if key == 'tree' else str(v)
    v = row.get(key)
    v = v if isinstance(v, (int, float)) else num(row, key)
    return '-' if v is None else f'{v:.{kind}f}'


def run_table(rows, latex):
    print()
    if latex:
        print('\\begin{tabular}{' + 'l' * len(RUN_TABLE) + '}')
        print('\\hline')
        print(' & '.join(h for h, _, _ in RUN_TABLE) + ' \\\\')
        print('\\hline')
        for r in rows:
            print(' & '.join(cell(r, k, t) for _, k, t in RUN_TABLE) + ' \\\\')
        print('\\hline')
        print('\\end{tabular}')
    else:
        print('| ' + ' | '.join(h for h, _, _ in RUN_TABLE) + ' |')
        print('|' + '---|' * len(RUN_TABLE))
        for r in rows:
            print('| ' + ' | '.join(cell(r, k, t) for _, k, t in RUN_TABLE) + ' |')


def check(groups, n_per_id):
    markers = {}
    for tree, rows in groups.items():
        per_id = {}
        for r in rows:
            per_id[r['target_id']] = per_id.get(r['target_id'], 0) + 1
            m = (num(r, 'marker_x'), num(r, 'marker_y'))
            if None not in m:
                ref = markers.setdefault(r['target_id'], (m, tree))
                if math.hypot(m[0] - ref[0][0], m[1] - ref[0][1]) > 0.02:
                    print(f'WARNING: marker {r["target_id"]} at {m[0]:.2f}, {m[1]:.2f} in {tree} '
                          f'run {r["run"]}, but at {ref[0][0]:.2f}, {ref[0][1]:.2f} in {ref[1]} '
                          '(world layout changed?)')
        for tid, n in sorted(per_id.items()):
            if n != n_per_id:
                print(f'NOTE: {tree} has {n} runs with ID {tid} (expected {n_per_id})')


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('csv', nargs='?', default='~/approach_test/results.csv')
    parser.add_argument('--baseline', default='~/nav_test/results_calibrated.csv',
                        help='navigation test CSV (straightforward tree); "" to leave out')
    parser.add_argument('--n-per-id', type=int, default=5,
                        help='baseline runs used per marker ID (first rows in the file)')
    parser.add_argument('--latex', action='store_true', help='tables as LaTeX')
    args, _ = parser.parse_known_args()  # ignore --ros-args from ros2 run

    rows = []
    if args.baseline:
        rows += load_baseline(args.baseline, args.n_per_id)
    if os.path.isfile(os.path.expanduser(args.csv)):
        rows += load_runs(args.csv)
    else:
        print(f'NOTE: {args.csv} does not exist (yet), baseline only')

    groups = {t: [r for r in rows if r['tree'] == t] for t in ORDER}
    groups = {t: rs for t, rs in groups.items() if rs}
    ids = sorted({r['target_id'] for r in rows}, key=lambda s: int(s) if s.isdigit() else s)
    check(groups, args.n_per_id)

    for tree, trs in groups.items():
        for tid in ids:
            summarise(f'{LABELS[tree]}, marker {tid}', [r for r in trs if r['target_id'] == tid])
        summarise(f'{LABELS[tree]}, all markers', trs)

    print('\n# Comparison')
    comparison_table(groups, ids, args.latex)
    print('\n# Runs')
    run_table([r for t in groups for r in groups[t]], args.latex)


if __name__ == '__main__':
    main()
