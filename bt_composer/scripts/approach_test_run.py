#!/usr/bin/env python3
"""One run of the approach comparison test in simulation, measured against the Gazebo ground truth.

Compares the closed-loop approach trees with the straightforward navigation test
(navigation_test_run.py, report Table 3):

  ApproachAruco          iterative: search -> goal reached? -> navigate to the full goal (<= 4 passes)
  ApproachArucoStepwise  stepwise:  search -> centre -> goal reached? -> step <= 1 m (<= 12 passes)

The whole tree is sent as ONE ExecuteTree goal to the worker server (action "composer").
Measured: wall and sim duration of the tree, number of navigate_to_pose / spin / get_aruco_pose
goals (from the action status topics), and the final ground-truth pose against the true goal
1.5 m in front of the marker (same definitions as navigation_test_run.py, which this script reuses).

Every run appends one row to the CSV. Exit code: 0 success, 1 measured failure, 2 error before
a row could be written (e.g. server or TF missing).
Relaunch the simulation before each run (approach_test_batch.py does this automatically), then:

  ros2 run bt_composer approach_test_run.py --ros-args -p tree:=ApproachAruco -p target_id:=1 -p run:=1
"""

import csv
import math
import os
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from action_msgs.msg import GoalStatusArray

from navigation_test_run import (NavigationTestRun, fmt, load_markers, se2_compose, se2_inverse,
                                 true_goal, wrap)


TREES = ('ApproachAruco', 'ApproachArucoStepwise')

COLUMNS = [
    'run', 'tree', 'target_id', 'stamp',
    'tree_ok', 'failed_step', 'return_message',
    't_total', 't_total_sim',
    'n_nav_goals', 'n_spin_goals', 'n_detect_goals',
    'start_x', 'start_y', 'start_yaw',
    'true_x', 'true_y', 'true_yaw',
    'est_x', 'est_y', 'est_yaw',
    'marker_x', 'marker_y',
    'goal_x', 'goal_y', 'goal_yaw',
    'goal_est_x', 'goal_est_y', 'goal_est_yaw', 'goal_est_err_xy',
    'dist_to_goal', 'yaw_err', 'bearing_err',
    'loc_err_xy', 'loc_err_yaw',
    'head_pan', 'head_tilt',
    'min_scan_range', 'collision', 'success',
    'xy_tolerance', 'yaw_tolerance', 'step_distance',
]

STATUS_TOPICS = {
    'n_nav_goals': '/navigate_to_pose/_action/status',
    'n_spin_goals': '/spin/_action/status',
    'n_detect_goals': '/get_aruco_pose/_action/status',
}


class ApproachTestRun(NavigationTestRun):

    def __init__(self):
        super().__init__(node_name='approach_test_run')
        # Parameters of the base class keep their meaning; these are new or have other defaults.
        self.tree = self.declare_parameter('tree', 'ApproachAruco').value
        self.step_distance = self.declare_parameter('step_distance', 1.0).value
        if self.tree not in TREES:
            raise ValueError(f'tree must be one of {TREES}, not "{self.tree}"')
        # Base class defaults: csv ~/nav_test/results.csv, step_timeout 300 s -> override defaults
        # unless they were set on the command line.
        if not self._param_overridden('csv'):
            self.csv_path = os.path.expanduser('~/approach_test/results.csv')
        if not self._param_overridden('step_timeout'):
            self.step_timeout = 900.0

        self._goal_ids = {k: set() for k in STATUS_TOPICS}
        status_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for key, topic in STATUS_TOPICS.items():
            self.create_subscription(GoalStatusArray, topic,
                                     lambda msg, k=key: self._on_status(k, msg), status_qos)
        self._count_goals = False

    def _param_overridden(self, name):
        """True if the parameter was given on the command line (differs from the base default)."""
        defaults = {'csv': '~/nav_test/results.csv', 'step_timeout': 300.0}
        return self.get_parameter(name).value != defaults[name]

    def _on_status(self, key, msg):
        if not self._count_goals:
            return
        with self._lock:
            for status in msg.status_list:
                self._goal_ids[key].add(bytes(status.goal_info.goal_id.uuid))

    def sim_now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ---------------- Run ----------------
    def run(self):
        row = {c: None for c in COLUMNS}
        row.update(run=self.run_no, tree=self.tree, target_id=self.target_id,
                   stamp=time.strftime('%Y-%m-%d %H:%M:%S'),
                   xy_tolerance=self.xy_tolerance, yaw_tolerance=self.yaw_tolerance,
                   step_distance=self.step_distance if self.tree == 'ApproachArucoStepwise' else None)

        markers = load_markers(self.world_file)
        if self.target_id not in markers:
            raise RuntimeError(f'no marker with ID {self.target_id} in {self.world_file}')
        marker = markers[self.target_id]
        goal = true_goal(marker, self.distance, self.target_id)
        row.update(marker_x=marker[0], marker_y=marker[1],
                   goal_x=goal[0], goal_y=goal[1], goal_yaw=goal[2])

        if not self.client.wait_for_server(timeout_sec=30.0):
            raise RuntimeError(f'action server "{self.action_name}" not available')

        # Align world (Gazebo) and map (SLAM) while the robot stands still
        start_true = self.ground_truth()
        start_est = self.estimate()
        world_from_map = se2_compose(start_true, se2_inverse(start_est))
        row.update(start_x=start_true[0], start_y=start_true[1], start_yaw=start_true[2])
        self.get_logger().info(
            f'{self.tree}, ID {self.target_id}, run {self.run_no}: '
            f'start (Gazebo) {start_true[0]:.3f}, {start_true[1]:.3f}, {start_true[2]:.3f}; '
            f'true goal {goal[0]:.3f}, {goal[1]:.3f}, {goal[2]:.3f}')
        self.check_start_pose(start_true)

        payload = (f'target_id={self.target_id},offset=0.0;0.0;{self.distance};0.0;3.14159;0.0,'
                   f'orientation_mode=planar,speed_limit={self.speed_limit},'
                   f'xy_tolerance={self.xy_tolerance},yaw_tolerance={self.yaw_tolerance}')
        if self.tree == 'ApproachArucoStepwise':
            payload += f',step_distance={self.step_distance}'

        # Goals that are still listed from before the run (transient local) are not counted
        time.sleep(0.5)
        with self._lock:
            for ids in self._goal_ids.values():
                ids.clear()
        self._count_goals = True
        self._record_scan = True

        sim_t0 = self.sim_now()
        ok, msg, dt = self.execute_tree(self.tree, payload)
        row.update(tree_ok=ok, t_total=dt, t_total_sim=self.sim_now() - sim_t0,
                   return_message=msg)
        if not ok:
            row['failed_step'] = 'timeout' if dt >= self.step_timeout else 'tree'
        elif msg:
            try:
                _frame, gx, gy, gyaw = msg.split(';')
                g = se2_compose(world_from_map, (float(gx), float(gy), float(gyaw)))
                row.update(goal_est_x=g[0], goal_est_y=g[1], goal_est_yaw=g[2],
                           goal_est_err_xy=math.hypot(g[0] - goal[0], g[1] - goal[1]))
            except ValueError:
                self.get_logger().warn(f'cannot parse result pose "{msg}"')

        # Final measurement (also after a failure: the robot is where it stopped)
        time.sleep(1.0)  # let the base and the localisation settle
        self._count_goals = False
        true = self.ground_truth()
        est = se2_compose(world_from_map, self.estimate())
        with self._lock:
            pan = self._joints.get('head_1_joint')
            tilt = self._joints.get('head_2_joint')
            for key, ids in self._goal_ids.items():
                row[key] = len(ids)
        row.update(true_x=true[0], true_y=true[1], true_yaw=true[2],
                   est_x=est[0], est_y=est[1], est_yaw=est[2],
                   dist_to_goal=math.hypot(true[0] - goal[0], true[1] - goal[1]),
                   yaw_err=wrap(true[2] - goal[2]),
                   bearing_err=wrap(math.atan2(marker[1] - true[1], marker[0] - true[0]) - true[2]),
                   loc_err_xy=math.hypot(est[0] - true[0], est[1] - true[1]),
                   loc_err_yaw=wrap(est[2] - true[2]),
                   head_pan=pan, head_tilt=tilt)
        row['success'] = (ok and row['dist_to_goal'] <= self.xy_tolerance
                          and abs(row['yaw_err']) <= self.yaw_tolerance)
        return self.finish(row)

    def finish(self, row):
        self._record_scan = False
        with self._lock:
            min_range = self._min_range
        if math.isfinite(min_range):
            row['min_scan_range'] = min_range
            row['collision'] = min_range < self.collision_range
        if row['success'] is None:
            row['success'] = False

        os.makedirs(os.path.dirname(self.csv_path) or '.', exist_ok=True)
        new_file = not os.path.isfile(self.csv_path) or os.path.getsize(self.csv_path) == 0
        with open(self.csv_path, 'a', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=COLUMNS)
            if new_file:
                writer.writeheader()
            writer.writerow({k: fmt(v) for k, v in row.items()})

        summary = ', '.join(f'{k}={fmt(row[k])}' for k in (
            'tree_ok', 't_total', 'n_nav_goals', 'n_spin_goals', 'dist_to_goal', 'yaw_err',
            'loc_err_xy', 'min_scan_range', 'collision', 'success'))
        self.get_logger().info(f'{self.tree} run {self.run_no} (ID {self.target_id}): {summary}')
        self.get_logger().info(f'row appended to {self.csv_path}')
        return bool(row['success'])


def main():
    rclpy.init()
    code = 2
    node = None
    executor = MultiThreadedExecutor()
    try:
        node = ApproachTestRun()
        executor.add_node(node)
        threading.Thread(target=executor.spin, daemon=True).start()
        code = 0 if node.run() else 1
    except Exception as ex:  # noqa: BLE001
        if node is not None:
            node.get_logger().error(str(ex))
        else:
            print(f'error: {ex}')
        code = 2
    finally:
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    raise SystemExit(code)


if __name__ == '__main__':
    main()
