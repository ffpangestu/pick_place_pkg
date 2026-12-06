#!/usr/bin/env python3
"""Summary of the navigation test runs written by navigation_test_run.py.

  ros2 run bt_composer navigation_test_summary.py [results.csv] [--latex]

Prints, per marker and overall: search success, overall success (within 0.25 m / 0.25 rad of
the true goal), mean / standard deviation / max of the remaining distance, the orientation
errors and the localisation error, and the number of collisions (LiDAR). Then the per-run
table (Markdown, or LaTeX with --latex).
"""

import argparse
import csv
import os
import statistics


def num(row, key):
    v = row.get(key, '')
    return float(v) if v not in ('', None) else None


def flag(row, key):
    return row.get(key, '') in ('1', 'True', 'true')


def stats(values):
    values = [v for v in values if v is not None]
    if not values:
        return '-'
    sd = statistics.stdev(values) if len(values) > 1 else 0.0
    return f'{statistics.mean(values):.3f} ± {sd:.3f} (max {max(values):.3f}, n={len(values)})'


def summarise(label, rows):
    n = len(rows)
    print(f'\n## {label}: {n} runs')
    if not n:
        return
    count = lambda key: sum(flag(r, key) for r in rows)  # noqa: E731
    print(f'- search successful:     {count("search_ok")}/{n}')
    print(f'- navigation successful: {count("nav_ok")}/{n}')
    print(f'- centring successful:   {count("center_ok")}/{n}')
    print(f'- run successful:        {count("success")}/{n}  (≤ 0.25 m and ≤ 0.25 rad, ground truth)')
    print(f'- collisions (LiDAR):    {count("collision")}/{n}')
    print(f'- remaining distance after navigation [m]: '
          f'{stats(num(r, "dist_to_goal_nav") for r in rows)}')
    print(f'- remaining distance after centring [m]:   {stats(num(r, "dist_to_goal") for r in rows)}')
    print(f'- |yaw error| to goal after centring [rad]: '
          f'{stats(abs(v) if (v := num(r, "yaw_err")) is not None else None for r in rows)}')
    print(f'- |bearing error| to marker [rad]:         '
          f'{stats(abs(v) if (v := num(r, "bearing_err")) is not None else None for r in rows)}')
    print(f'- localisation error xy [m]:               {stats(num(r, "loc_err_xy") for r in rows)}')
    print(f'- |localisation error yaw| [rad]:          '
          f'{stats(abs(v) if (v := num(r, "loc_err_yaw")) is not None else None for r in rows)}')
    print(f'- goal estimate error xy [m]:              {stats(num(r, "goal_est_err_xy") for r in rows)}')
    print(f'- min. LiDAR range [m]:                    {stats(num(r, "min_scan_range") for r in rows)}')


TABLE = [
    ('Run', 'run', None), ('ID', 'target_id', None),
    ('Search', 'search_ok', 'flag'), ('Nav', 'nav_ok', 'flag'), ('Centre', 'center_ok', 'flag'),
    ('d goal [m]', 'dist_to_goal', 3), ('yaw err [rad]', 'yaw_err', 3),
    ('bearing err [rad]', 'bearing_err', 3),
    ('loc err [m]', 'loc_err_xy', 3), ('loc yaw err [rad]', 'loc_err_yaw', 3),
    ('min scan [m]', 'min_scan_range', 2), ('Success', 'success', 'flag'),
]


def cell(row, key, kind):
    if kind == 'flag':
        return 'yes' if flag(row, key) else 'no'
    if kind is None:
        return row.get(key, '')
    v = num(row, key)
    return '-' if v is None else f'{v:.{kind}f}'


def print_table(rows, latex):
    print()
    if latex:
        print('\\begin{tabular}{' + 'l' * len(TABLE) + '}')
        print('\\hline')
        print(' & '.join(h for h, _, _ in TABLE) + ' \\\\')
        print('\\hline')
        for r in rows:
            print(' & '.join(cell(r, k, t) for _, k, t in TABLE) + ' \\\\')
        print('\\hline')
        print('\\end{tabular}')
    else:
        print('| ' + ' | '.join(h for h, _, _ in TABLE) + ' |')
        print('|' + '---|' * len(TABLE))
        for r in rows:
            print('| ' + ' | '.join(cell(r, k, t) for _, k, t in TABLE) + ' |')


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('csv', nargs='?', default='~/nav_test/results.csv')
    parser.add_argument('--latex', action='store_true', help='per-run table as LaTeX')
    args, _ = parser.parse_known_args()  # ignore --ros-args from ros2 run

    with open(os.path.expanduser(args.csv), newline='') as f:
        rows = list(csv.DictReader(f))

    ids = sorted({r['target_id'] for r in rows}, key=lambda s: int(s) if s.isdigit() else s)
    for marker_id in ids:
        summarise(f'Marker {marker_id}', [r for r in rows if r['target_id'] == marker_id])
    if len(ids) > 1:
        summarise('All markers', rows)
    print_table(rows, args.latex)


if __name__ == '__main__':
    main()
