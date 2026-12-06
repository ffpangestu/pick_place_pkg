#!/usr/bin/env python3
"""Summary of the camera centring test runs written by center_camera_test_run.py.

  ros2 run bt_composer center_camera_test_summary.py [results.csv] [--latex]

Prints per tree (open loop CenterCameraOnAruco vs. closed loop CenterCameraOnArucoIterative):
centred rate (final error within the tolerances), tree success, the horizontal / vertical
centring error before and after (mean ± standard deviation, median, max of the absolute
value, in rad and deg), the number of base rotations (Nav2 Spin goals) and the duration.

Turn size vs. remaining error: the base heading error before the tree (init_base_err =
head pan - err_h, the rotation the centring has to make) against the remaining |err_h|,
as a least-squares line |err_h| = a + b * |turn| with the correlation r. For the open loop,
b is the part of the turn that is left as error (overshoot / odometry); for the closed loop
b should be close to 0, because the loop corrects until the tolerance is reached.

Then the per-run table (Markdown, or LaTeX with --latex).
"""

import argparse
import csv
import math
import os
import statistics


TREES = ['CenterCameraOnAruco', 'CenterCameraOnArucoIterative']
OLD_TREE_NAMES = {'CenterCameraOnArucoAdaptive': 'CenterCameraOnArucoIterative'}


def num(row, key):
    v = row.get(key, '')
    return float(v) if v not in ('', None) else None


def flag(row, key):
    return row.get(key, '') in ('1', 'True', 'true')


def abs_values(rows, key):
    return [abs(v) for r in rows if (v := num(r, key)) is not None]


def stats(values, deg=False):
    if not values:
        return '-'
    sd = statistics.stdev(values) if len(values) > 1 else 0.0
    text = (f'{statistics.mean(values):.4f} ± {sd:.4f} (median {statistics.median(values):.4f}, '
            f'max {max(values):.4f}, n={len(values)})')
    if deg:
        text += f'  = {math.degrees(statistics.mean(values)):.2f}° mean'
    return text


def summarise(label, rows):
    n = len(rows)
    print(f'\n## {label}: {n} runs')
    if not n:
        return
    tol = rows[0].get('tolerance_h', ''), rows[0].get('tolerance_v', '')
    print(f'- centred:          {sum(flag(r, "centered") for r in rows)}/{n}  '
          f'(|err_h| ≤ {tol[0]} rad and |err_v| ≤ {tol[1]} rad)')
    print(f'- tree successful:  {sum(flag(r, "tree_ok") for r in rows)}/{n}')
    print(f'- |turn| before [rad]:  {stats(abs_values(rows, "init_base_err"), True)}'
          '  (base heading error = head pan - err_h)')
    print(f'- |err_h| before [rad]: {stats(abs_values(rows, "init_err_h"), True)}'
          '  (in the image, head possibly turned)')
    print(f'- |err_h| after  [rad]: {stats(abs_values(rows, "final_err_h"), True)}')
    print(f'- |err_v| before [rad]: {stats(abs_values(rows, "init_err_v"), True)}')
    print(f'- |err_v| after  [rad]: {stats(abs_values(rows, "final_err_v"), True)}')
    print(f'- err after      [rad]: {stats(abs_values(rows, "final_err"), True)}')
    print(f'- Spin goals:           {stats([v for r in rows if (v := num(r, "n_spins")) is not None])}')
    print(f'- duration [s]:         {stats([v for r in rows if (v := num(r, "duration")) is not None])}')
    print(f'- |err_h| after vs. |turn|: {fit(rows)}')


def fit(rows):
    pairs = [(abs(t), abs(e)) for r in rows
             if (t := num(r, 'init_base_err')) is not None and (e := num(r, 'final_err_h')) is not None]
    if len(pairs) < 3:
        return f'- (needs >= 3 runs, have {len(pairs)})'
    xs, ys = zip(*pairs)
    if len(set(xs)) < 2:
        return '- (all turns equal)'
    line = statistics.linear_regression(xs, ys)
    r = statistics.correlation(xs, ys) if len(set(ys)) > 1 else float('nan')
    return (f'|err_h| = {line.intercept:.4f} + {line.slope:.3f} * |turn|  '
            f'(r = {r:.2f}, n = {len(pairs)}, turns {min(xs):.2f} - {max(xs):.2f} rad)')


TABLE = [
    ('Run', 'run', None), ('Tree', 'tree', None),
    ('yaw', 'dist_base_yaw', 2), ('pan', 'init_head_pan', 2),
    ('turn [rad]', 'init_base_err', 3), ('err_h0 [rad]', 'init_err_h', 3), ('err_v0 [rad]', 'init_err_v', 3),
    ('err_h [rad]', 'final_err_h', 3), ('err_v [rad]', 'final_err_v', 3),
    ('Spins', 'n_spins', 0), ('t [s]', 'duration', 1),
    ('Centred', 'centered', 'flag'), ('Failed', 'failed_step', None),
]


def cell(row, key, kind):
    if kind == 'flag':
        return 'yes' if flag(row, key) else 'no'
    if kind is None:
        v = row.get(key, '')
        return v.replace('CenterCameraOnAruco', 'CCOA') if key == 'tree' else v
    v = num(row, key)
    return '-' if v is None else f'{v:.{kind}f}'


def print_table(rows, latex):
    print()
    header = [h for h, _, _ in TABLE]
    lines = [[cell(r, k, kind) for _, k, kind in TABLE] for r in rows]
    if latex:
        print('\\begin{tabular}{' + 'l' * len(header) + '}')
        print(' & '.join(header).replace('_', '\\_') + ' \\\\ \\hline')
        for line in lines:
            print(' & '.join(line).replace('_', '\\_') + ' \\\\')
        print('\\end{tabular}')
    else:
        print('| ' + ' | '.join(header) + ' |')
        print('|' + '---|' * len(header))
        for line in lines:
            print('| ' + ' | '.join(line) + ' |')


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('csv', nargs='?', default='~/center_test/results.csv')
    parser.add_argument('--latex', action='store_true', help='per-run table as LaTeX')
    args = parser.parse_args()

    path = os.path.expanduser(args.csv)
    with open(path, newline='') as f:
        rows = list(csv.DictReader(f))
    for r in rows:  # runs recorded before the rename
        r['tree'] = OLD_TREE_NAMES.get(r['tree'], r['tree'])
    print(f'# Camera centring test: {path}')
    for tree in TREES + sorted({r['tree'] for r in rows} - set(TREES)):
        tree_rows = [r for r in rows if r['tree'] == tree]
        if tree_rows:
            summarise(tree, tree_rows)
    print_table(rows, args.latex)


if __name__ == '__main__':
    main()
