#!/usr/bin/env python3
"""One run of the camera centring test in simulation: open loop vs. closed loop.

Compares the two centring trees on the worker server (action "composer"):

  CenterCameraOnAruco          open loop: centre once, no check
  CenterCameraOnArucoIterative  closed loop: centre, check IsCameraCenteredOnAruco in the
                               camera image, centre again until centred (at most 8 passes)

A run:
  1. disturbance: base turned by base_yaw (Nav2 Spin), e.g. so the marker is out of view
  2. SearchAruco finds target_id (search:=true, default) and leaves the head where it
     found it (pan 0 or +-0.7), like in ApproachAruco.
     With search:=false the head is moved to (head_pan, head_tilt) instead; the marker
     must then still be in view (else the row is written with failed_step=visible).
  3. initial error measured with /get_aruco_pose
  4. the centring tree is executed; the Nav2 Spin goals sent meanwhile are counted (n_spins)
  5. final error measured with /get_aruco_pose (mean of 3 detections)

Metric (the same as IsCameraCenteredOnAruco): angle between the optical axis and the marker
centre, from the marker position (x, y, z) in the camera optical frame:
  err_h = atan2(x, z) (> 0: marker right), err_v = atan2(y, z) (> 0: marker below),
  err = atan2(hypot(x, y), z), all in rad.
Before the tree the head may be turned (SearchAruco), so the starting error is also given as
the base heading error init_base_err = head_pan - err_h: the rotation the base has to make.
The error is measured outside the tree, so both trees are scored the same way.

Every run appends one row to the CSV (also when a step fails). The robot should stand
1.5 - 3 m in front of the marker, e.g. after the navigation test:

  ros2 run bt_composer center_camera_test_run.py --ros-args \
      -p tree:=CenterCameraOnAruco -p target_id:=1 -p run:=1 -p base_yaw:=0.6
  ros2 run bt_composer center_camera_test_summary.py ~/center_test/results.csv
"""

import csv
import math
import os
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from action_msgs.msg import GoalStatus, GoalStatusArray
from aruco_pose.action import GetArucoPose
from btcpp_ros2_interfaces.action import ExecuteTree
from btcpp_ros2_interfaces.msg import NodeStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from nav2_msgs.action import Spin
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint


COLUMNS = [
    'run', 'tree', 'target_id', 'stamp',
    'dist_base_yaw', 'search', 'dist_head_pan', 'dist_head_tilt',
    'tolerance_h', 'tolerance_v',
    'search_ok', 't_search', 'search_head_pan',
    'failed_step', 'tree_ok', 'duration', 'n_spins',
    'camera_frame', 'marker_dist',
    'init_head_pan', 'init_base_err',
    'init_err_h', 'init_err_v', 'init_err',
    'final_err_h', 'final_err_v', 'final_err',
    'head_pan', 'head_tilt', 'centered',
]


def fmt(v):
    if v is None:
        return ''
    if isinstance(v, bool):
        return int(v)
    if isinstance(v, float):
        return f'{v:.4f}'
    return v


def centring_error(p):
    """(err_h, err_v, err) in rad for a marker position in the camera optical frame."""
    return (math.atan2(p.x, p.z), math.atan2(p.y, p.z),
            math.atan2(math.hypot(p.x, p.y), p.z))


class CenterCameraTestRun(Node):

    def __init__(self):
        super().__init__('center_camera_test_run',
                         parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        p = self.declare_parameter
        self.tree = p('tree', 'CenterCameraOnArucoIterative').value
        self.target_id = p('target_id', 1).value
        self.run_no = p('run', 0).value
        self.csv_path = os.path.expanduser(p('csv', '~/center_test/results.csv').value)
        self.distance = p('distance', 1.5).value
        self.tolerance_h = p('tolerance_h', 0.05).value
        self.tolerance_v = p('tolerance_v', 0.05).value
        self.search = p('search', True).value
        self.head_pan = p('head_pan', 0.0).value
        self.head_tilt = p('head_tilt', 0.0).value
        self.base_yaw = p('base_yaw', 0.0).value
        self.samples = p('samples', 3).value
        self.settle = p('settle', 1.0).value
        self.action_name = p('action_name', 'composer').value
        self.step_timeout = p('step_timeout', 180.0).value

        self._lock = threading.Lock()
        self._joints = {}
        # All Spin goal IDs seen on the status topic. The status array repeats older goals
        # until they expire, so a run counts the IDs that are new during the tree.
        self._spin_goals = set()

        self.create_subscription(JointState, '/joint_states', self._on_joints, 10)
        # Action status topics are reliable + transient local
        status_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(GoalStatusArray, '/spin/_action/status', self._on_spin_status,
                                 status_qos)
        self.tree_client = ActionClient(self, ExecuteTree, self.action_name)
        self.aruco_client = ActionClient(self, GetArucoPose, '/get_aruco_pose')
        self.head_client = ActionClient(self, FollowJointTrajectory,
                                        '/head_controller/follow_joint_trajectory')
        self.spin_client = ActionClient(self, Spin, '/spin')

    # ---------------- Callbacks ----------------
    def _on_joints(self, msg):
        with self._lock:
            for name, pos in zip(msg.name, msg.position):
                self._joints[name] = pos

    def _on_spin_status(self, msg):
        with self._lock:
            for status in msg.status_list:
                self._spin_goals.add(bytes(status.goal_info.goal_id.uuid))

    # ---------------- Helpers ----------------
    @staticmethod
    def _wait(future, timeout):
        end = time.monotonic() + timeout
        while not future.done():
            if time.monotonic() > end:
                return False
            time.sleep(0.05)
        return True

    def _send(self, client, goal, timeout, label):
        """Send a goal and wait for the result; returns the wrapped result or None."""
        if not client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error(f'{label}: action server not available')
            return None
        send_future = client.send_goal_async(goal)
        if not self._wait(send_future, 10.0):
            self.get_logger().error(f'{label}: goal not answered')
            return None
        handle = send_future.result()
        if not handle.accepted:
            self.get_logger().error(f'{label}: goal rejected')
            return None
        result_future = handle.get_result_async()
        if not self._wait(result_future, timeout):
            self.get_logger().error(f'{label}: timeout after {timeout} s, cancelling')
            self._wait(handle.cancel_goal_async(), 10.0)
            return None
        return result_future.result()

    def move_head(self, pan, tilt):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ['head_1_joint', 'head_2_joint']
        point = JointTrajectoryPoint(positions=[pan, tilt], time_from_start=Duration(sec=2))
        goal.trajectory.points = [point]
        res = self._send(self.head_client, goal, 15.0, 'head')
        return res is not None and res.result.error_code == FollowJointTrajectory.Result.SUCCESSFUL

    def spin(self, yaw):
        goal = Spin.Goal(target_yaw=yaw, time_allowance=Duration(sec=15))
        res = self._send(self.spin_client, goal, 20.0, 'spin')
        return res is not None and res.status == GoalStatus.STATUS_SUCCEEDED

    def detect(self):
        """Marker position of target_id in the camera frame, or None if it is not seen."""
        res = self._send(self.aruco_client, GetArucoPose.Goal(), 10.0, 'get_aruco_pose')
        if res is None or not res.result.success:
            return None
        for marker_id, pose in zip(res.result.ids, res.result.poses):
            if marker_id == self.target_id:
                return pose
        return None

    def measure(self, samples):
        """Mean centring error over several detections: (err_h, err_v, err, z, frame) or None."""
        values = []
        frame = ''
        for _ in range(samples):
            pose = self.detect()
            if pose is not None and pose.pose.position.z > 0.0:
                values.append((*centring_error(pose.pose.position), pose.pose.position.z))
                frame = pose.header.frame_id
            time.sleep(0.2)
        if not values:
            return None
        mean = [sum(v[i] for v in values) / len(values) for i in range(4)]
        return (*mean, frame)

    def execute_tree(self, tree, payload):
        """Send one ExecuteTree goal; returns (success, duration in s)."""
        self.get_logger().info(f'{tree}: payload "{payload}"')
        t0 = time.monotonic()
        res = self._send(self.tree_client, ExecuteTree.Goal(target_tree=tree, payload=payload),
                         self.step_timeout, tree)
        dt = time.monotonic() - t0
        if res is None:
            return False, dt
        ok = res.result.node_status.status == NodeStatus.SUCCESS
        self.get_logger().info(f'{tree}: {"SUCCESS" if ok else "FAILURE"} '
                               f'"{res.result.return_message}" after {dt:.1f} s')
        return ok, dt

    # ---------------- Run ----------------
    def run(self):
        row = {c: None for c in COLUMNS}
        row.update(run=self.run_no, tree=self.tree, target_id=self.target_id,
                   stamp=time.strftime('%Y-%m-%d %H:%M:%S'),
                   dist_base_yaw=self.base_yaw, search=self.search,
                   dist_head_pan=None if self.search else self.head_pan,
                   dist_head_tilt=None if self.search else self.head_tilt,
                   tolerance_h=self.tolerance_h, tolerance_v=self.tolerance_v)

        if not self.tree_client.wait_for_server(timeout_sec=30.0):
            raise RuntimeError(f'action server "{self.action_name}" not available')

        payload = (f'target_id={self.target_id},offset=0.0;0.0;{self.distance};0.0;3.14159;0.0,'
                   f'orientation_mode=planar,tolerance_h={self.tolerance_h},'
                   f'tolerance_v={self.tolerance_v}')

        # 1. Disturbance: turn the base away from the marker
        if abs(self.base_yaw) > 1e-3 and not self.spin(self.base_yaw):
            row['failed_step'] = 'disturb_base'
            return self.finish(row)

        # 2. Find the marker: SearchAruco leaves the head where it found target_id
        #    (pan 0 or +-0.7). Without search: move the head to (head_pan, head_tilt).
        if self.search:
            ok, dt = self.execute_tree('SearchAruco', payload)
            with self._lock:
                search_pan = self._joints.get('head_1_joint')
            row.update(search_ok=ok, t_search=dt, search_head_pan=search_pan)
            if not ok:
                row['failed_step'] = 'search'
                return self.finish(row)
        elif not self.move_head(self.head_pan, self.head_tilt):
            row['failed_step'] = 'disturb_head'
            return self.finish(row)
        time.sleep(self.settle)

        # 3. Initial error
        init = self.measure(1)
        if init is None:
            self.get_logger().error(f'marker {self.target_id} not in view before centring')
            row['failed_step'] = 'visible'
            return self.finish(row)
        with self._lock:
            init_pan = self._joints.get('head_1_joint')
        row.update(init_err_h=init[0], init_err_v=init[1], init_err=init[2],
                   init_head_pan=init_pan)
        if init_pan is not None:
            # Base heading error: bearing of the marker relative to the base. The camera looks
            # init_pan to the left (pan > 0 = left), the marker is err_h to the right of the
            # optical axis (err_h > 0 = right). This is the rotation the centring has to make.
            row['init_base_err'] = init_pan - init[0]

        # 4. Centring tree
        time.sleep(0.5)  # status messages of the search / disturbance spins
        with self._lock:
            spins_before = set(self._spin_goals)
        ok, dt = self.execute_tree(self.tree, payload)
        time.sleep(0.5)  # last status message
        with self._lock:
            n_spins = len(self._spin_goals - spins_before)
        row.update(tree_ok=ok, duration=dt, n_spins=n_spins)
        if not ok:
            row['failed_step'] = 'tree'

        # 5. Final error (also after a failed tree: the camera is where it stopped)
        time.sleep(self.settle)
        final = self.measure(self.samples)
        with self._lock:
            row.update(head_pan=self._joints.get('head_1_joint'),
                       head_tilt=self._joints.get('head_2_joint'))
        if final is None:
            row['failed_step'] = row['failed_step'] or 'final_visible'
            return self.finish(row)
        row.update(final_err_h=final[0], final_err_v=final[1], final_err=final[2],
                   marker_dist=final[3], camera_frame=final[4])
        row['centered'] = (abs(final[0]) <= self.tolerance_h
                           and abs(final[1]) <= self.tolerance_v)
        return self.finish(row)

    def finish(self, row):
        if row['centered'] is None:
            row['centered'] = False
        os.makedirs(os.path.dirname(self.csv_path) or '.', exist_ok=True)
        new_file = not os.path.isfile(self.csv_path) or os.path.getsize(self.csv_path) == 0
        with open(self.csv_path, 'a', newline='') as f:
            writer = csv.DictWriter(f, fieldnames=COLUMNS)
            if new_file:
                writer.writeheader()
            writer.writerow({k: fmt(v) for k, v in row.items()})

        summary = ', '.join(f'{k}={fmt(row[k])}' for k in (
            'tree_ok', 'n_spins', 'duration', 'init_base_err', 'init_err_h', 'init_err_v',
            'final_err_h', 'final_err_v', 'centered', 'failed_step'))
        self.get_logger().info(f'run {self.run_no} ({self.tree}, ID {self.target_id}): {summary}')
        self.get_logger().info(f'row appended to {self.csv_path}')
        return bool(row['centered'])


def main():
    rclpy.init()
    node = CenterCameraTestRun()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    code = 1
    try:
        code = 0 if node.run() else 1
    except Exception as ex:  # noqa: BLE001
        node.get_logger().error(str(ex))
        code = 2
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
    raise SystemExit(code)


if __name__ == '__main__':
    main()
