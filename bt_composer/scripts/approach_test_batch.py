#!/usr/bin/env python3
"""Runs the approach comparison test automatically: for every run the simulation is launched
fresh (headless), approach_test_run.py measures one tree, and the simulation is shut down again.

  ros2 run bt_composer approach_test_batch.py --dry-run    # 1 run per tree, ID 1 -> ~/approach_test/trial.csv
  ros2 run bt_composer approach_test_batch.py              # 5 runs x ID 1, 2 x both trees -> results.csv

Order: for each run number, for each ID, for each tree (the trees alternate under the same
conditions). Runs already in the CSV (tree, target_id, run) are skipped, so the same command
resumes after an interruption. An error before a row was written (exit code 2 of
approach_test_run.py, or the simulation did not come up) is retried with a fresh launch;
a measured failure is a valid result and is kept.
Do not start it while another simulation is running.
"""

import argparse
import csv
import os
import signal
import subprocess
import sys
import time

TREES = ['ApproachAruco', 'ApproachArucoStepwise']
READY_TIMEOUT = 300.0


def log(msg):
    print(f'[{time.strftime("%H:%M:%S")}] {msg}', flush=True)


def done_runs(csv_path):
    if not os.path.isfile(csv_path):
        return set()
    with open(csv_path, newline='') as f:
        return {(r['tree'], r['target_id'], r['run']) for r in csv.DictReader(f)}


def gz_running():
    return subprocess.run(['pgrep', '-x', 'gzserver'], capture_output=True).returncode == 0


def kill_leftovers():
    for name in ('gzserver', 'gzclient'):
        subprocess.run(['pkill', '-9', '-x', name], capture_output=True)


def wait_ready(timeout, settle):
    """Wait until the simulation can run a test: composer server, Nav2 active, TF map ->
    base_footprint and ground truth. Runs in a child process so that rclpy starts fresh each time."""
    code = f'''
import sys, time, rclpy
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.time import Time
from btcpp_ros2_interfaces.action import ExecuteTree
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener
rclpy.init()
n = rclpy.create_node('approach_test_ready',
                      parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
gt = []
n.create_subscription(Odometry, '/ground_truth_odom', lambda m: gt.append(1), 10)
buf = Buffer(); TransformListener(buf, n)
composer = ActionClient(n, ExecuteTree, 'composer')
state = n.create_client(GetState, '/bt_navigator/get_state')
end = time.monotonic() + {timeout}
missing = ''
while time.monotonic() < end:
    rclpy.spin_once(n, timeout_sec=0.5)
    if not composer.server_is_ready():
        missing = 'composer action server'; continue
    if not state.service_is_ready():
        missing = 'bt_navigator'; continue
    fut = state.call_async(GetState.Request())
    rclpy.spin_until_future_complete(n, fut, timeout_sec=2.0)
    if not fut.done() or fut.result().current_state.id != 3:
        missing = 'bt_navigator not active'; continue
    if not buf.can_transform('map', 'base_footprint', Time()):
        missing = 'TF map -> base_footprint'; continue
    if not gt:
        missing = 'ground truth'; continue
    print('ready', flush=True); sys.exit(0)
print('not ready: ' + missing, flush=True); sys.exit(1)
'''
    res = subprocess.run([sys.executable, '-c', code], capture_output=True, text=True,
                         timeout=timeout + 60)
    out = (res.stdout.strip().splitlines() or [''])[-1]
    if res.returncode != 0:
        return False, out or res.stderr.strip()[-300:]
    time.sleep(settle)
    return True, out


class Simulation:

    def __init__(self, log_path, headless):
        self.log_file = open(log_path, 'w')
        cmd = ['ros2', 'launch', 'bt_composer', 'simulation.launch.xml']
        if headless:
            cmd += ['gzclient:=False', 'rviz:=False']
        self.proc = subprocess.Popen(cmd, stdout=self.log_file, stderr=subprocess.STDOUT,
                                     start_new_session=True)

    def stop(self):
        try:
            pgid = os.getpgid(self.proc.pid)
        except ProcessLookupError:
            pgid = None
        if pgid is not None:
            for sig, wait in ((signal.SIGINT, 30), (signal.SIGTERM, 10), (signal.SIGKILL, 5)):
                try:
                    os.killpg(pgid, sig)
                except ProcessLookupError:
                    break
                try:
                    self.proc.wait(timeout=wait)
                except subprocess.TimeoutExpired:
                    continue
                # the launch process is gone; make sure the rest of its group is too
                time.sleep(2)
                try:
                    os.killpg(pgid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                break
        kill_leftovers()
        self.log_file.close()
        time.sleep(5)


def run_one(args, tree, target_id, run_no, log_dir):
    """Returns the exit code of approach_test_run.py (0/1 measured, 2 error, 3 sim not ready)."""
    name = f'{tree}_id{target_id}_run{run_no}'
    sim = Simulation(os.path.join(log_dir, name + '.launch.log'), not args.gui)
    try:
        ok, info = wait_ready(READY_TIMEOUT, args.settle)
        if not ok:
            log(f'{name}: simulation not ready ({info})')
            return 3
        log(f'{name}: simulation ready, running the tree')
        cmd = ['ros2', 'run', 'bt_composer', 'approach_test_run.py', '--ros-args',
               '-p', f'tree:={tree}', '-p', f'target_id:={target_id}', '-p', f'run:={run_no}',
               '-p', f'csv:={args.csv}', '-p', f'step_timeout:={args.tree_timeout}']
        with open(os.path.join(log_dir, name + '.run.log'), 'w') as f:
            try:
                res = subprocess.run(cmd, stdout=f, stderr=subprocess.STDOUT,
                                     timeout=args.tree_timeout + 180)
                return res.returncode
            except subprocess.TimeoutExpired:
                log(f'{name}: run script did not finish')
                return 2
    finally:
        sim.stop()


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--trees', nargs='+', default=TREES, choices=TREES)
    parser.add_argument('--ids', nargs='+', type=int, default=[1, 2])
    parser.add_argument('--runs', type=int, default=5)
    parser.add_argument('--csv', default=None, help='default ~/approach_test/results.csv')
    parser.add_argument('--settle', type=float, default=20.0,
                        help='wait after the simulation is ready (s)')
    parser.add_argument('--tree-timeout', type=float, default=900.0)
    parser.add_argument('--retries', type=int, default=1, help='retries after an error')
    parser.add_argument('--gui', action='store_true', help='with gzclient and RViz')
    parser.add_argument('--dry-run', action='store_true',
                        help='one run per tree with ID 1 into ~/approach_test/trial.csv')
    args, _ = parser.parse_known_args()
    # SIGTERM -> SystemExit, so the running simulation is still shut down (finally in run_one)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(130))

    if args.dry_run:
        args.ids, args.runs = [1], 1
        args.csv = args.csv or '~/approach_test/trial.csv'
    args.csv = os.path.expanduser(args.csv or '~/approach_test/results.csv')
    log_dir = os.path.join(os.path.dirname(args.csv), 'logs')
    os.makedirs(log_dir, exist_ok=True)

    if gz_running():
        log('gzserver is already running; stop the other simulation first')
        return 2

    plan = [(t, i, r) for r in range(1, args.runs + 1) for i in args.ids for t in args.trees]
    t_start = time.monotonic()
    errors = []
    for k, (tree, target_id, run_no) in enumerate(plan, 1):
        if (tree, str(target_id), str(run_no)) in done_runs(args.csv):
            log(f'[{k}/{len(plan)}] {tree} ID {target_id} run {run_no}: already in the CSV, skipped')
            continue
        for attempt in range(args.retries + 1):
            log(f'[{k}/{len(plan)}] {tree} ID {target_id} run {run_no}'
                + (f' (retry {attempt})' if attempt else ''))
            code = run_one(args, tree, target_id, run_no, log_dir)
            if code in (0, 1):
                log(f'  -> {"SUCCESS" if code == 0 else "measured failure"}')
                break
            log(f'  -> error (code {code}), see {log_dir}')
        else:
            errors.append((tree, target_id, run_no))
    log(f'batch finished after {(time.monotonic() - t_start) / 60:.1f} min'
        + (f'; not measured: {errors}' if errors else ''))

    subprocess.run(['ros2', 'run', 'bt_composer', 'approach_test_summary.py', args.csv])
    return 1 if errors else 0


if __name__ == '__main__':
    sys.exit(main())
