#!/usr/bin/env python3
"""One run of the navigation test in simulation, measured against the Gazebo ground truth.

The run consists of three sub-trees, each sent to the worker server (action "composer",
btcpp_ros2_interfaces/action/ExecuteTree), like behavior_trees/navigation_test.xml does:

  1. SearchAruco             search the assigned wall marker; returns the goal "map;x;y;yaw"
                             (1.5 m in front of the marker, heading towards the wall)
  2. NavigateWithSpeedLimit  drive to that goal (goal in the map frame)
  3. CenterCameraOnAruco     centre the camera on the marker (base rotation + head tilt);
                             parameter center_tree (CenterCameraOnArucoIterative = closed loop,
                             meant for the final centring before grasping)

Ground truth: /ground_truth_odom (Gazebo world frame, plugin libgazebo_world_odometry).
Localisation estimate: TF map -> base_footprint (SLAM). The two frames are aligned once at
the start of the run while the robot stands still; the SLAM map frame starts at the spawn pose.
The true goal is computed from the marker pose in lab_room_aruco.world (<state> block, read
at every run; parameter world_file). Save the world in Gazebo after moving a marker.

Every run appends one row to the CSV (also when a step fails; later columns stay empty).
Reset or relaunch the simulation before each run, then:

  ros2 run bt_composer navigation_test_run.py --ros-args -p target_id:=1 -p run:=1
  ros2 run bt_composer navigation_test_summary.py ~/nav_test/results.csv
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
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time

from ament_index_python.packages import get_package_share_directory

from btcpp_ros2_interfaces.action import ExecuteTree
from btcpp_ros2_interfaces.msg import NodeStatus
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState, LaserScan
from tf2_ros import Buffer, TransformListener


MARKER_MODEL = 'aruco_marker_250_6x6_{}'


def load_markers(world_file):
    """Marker poses (x, y, z, roll, pitch, yaw) from the <state> block of the world file,
    keyed by the ArUco ID on the texture. The model numbers are shifted: model
    aruco_marker_250_6x6_N shows ID N-1 (texture Aruco_6x6_250_<N-1>.png).
    Read at every run, so a marker moved in Gazebo and saved to the world is picked up.
    The marker is a thin box, so its z axis is the marker normal."""
    import xml.etree.ElementTree as ET
    world = ET.parse(world_file).getroot().find('world')
    markers = {}
    # The <state> block holds the pose saved from Gazebo; the model definitions are the
    # fallback for a world that was never saved with a state.
    sources = [st.findall('model') for st in world.findall('state')] + [world.findall('model')]
    for models in sources:
        for model in models:
            name = model.get('name', '')
            pose = model.find('pose')
            if not name.startswith(MARKER_MODEL.format('')) or pose is None:
                continue
            marker_id = int(name.rsplit('_', 1)[1]) - 1
            markers.setdefault(marker_id, tuple(float(v) for v in pose.text.split()))
    return markers


COLUMNS = [
    'run', 'target_id', 'stamp',
    'search_ok', 'nav_ok', 'center_ok', 'failed_step',
    't_search', 't_nav', 't_center',
    'start_x', 'start_y', 'start_yaw',
    'nav_x', 'nav_y', 'nav_yaw',
    'true_x', 'true_y', 'true_yaw',
    'est_x', 'est_y', 'est_yaw',
    'marker_x', 'marker_y',
    'goal_x', 'goal_y', 'goal_yaw',
    'goal_est_x', 'goal_est_y', 'goal_est_yaw',
    'dist_to_goal_nav', 'yaw_err_nav',
    'dist_to_goal', 'yaw_err', 'bearing_err',
    'loc_err_xy', 'loc_err_yaw', 'goal_est_err_xy',
    'head_pan', 'head_tilt',
    'min_scan_range', 'collision', 'success',
    'center_tree',
]


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def se2_compose(a, b):
    """a * b for planar poses (x, y, yaw)."""
    ax, ay, ath = a
    bx, by, bth = b
    return (ax + math.cos(ath) * bx - math.sin(ath) * by,
            ay + math.sin(ath) * bx + math.cos(ath) * by,
            wrap(ath + bth))


def se2_inverse(a):
    x, y, th = a
    c, s = math.cos(th), math.sin(th)
    return (-c * x - s * y, s * x - c * y, wrap(-th))


def true_goal(marker, distance, marker_id='?'):
    """Goal distance m in front of the marker (pose tuple) along its normal, heading
    towards the marker."""
    x, y, _z, roll, pitch, yaw = marker
    # z axis of R = Rz(yaw) * Ry(pitch) * Rx(roll)
    nx = math.cos(yaw) * math.sin(pitch) * math.cos(roll) + math.sin(yaw) * math.sin(roll)
    ny = math.sin(yaw) * math.sin(pitch) * math.cos(roll) - math.cos(yaw) * math.sin(roll)
    n = math.hypot(nx, ny)
    if n < 0.5:
        raise ValueError(f'marker {marker_id} is not on a wall (normal is not horizontal)')
    nx, ny = nx / n, ny / n
    return (x + distance * nx, y + distance * ny, math.atan2(-ny, -nx))


def fmt(v):
    if v is None:
        return ''
    if isinstance(v, bool):
        return int(v)
    if isinstance(v, float):
        return f'{v:.4f}'
    return v


class NavigationTestRun(Node):

    def __init__(self, node_name='navigation_test_run'):
        super().__init__(node_name,
                         parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        p = self.declare_parameter
        self.target_id = p('target_id', 1).value
        self.run_no = p('run', 0).value
        self.csv_path = os.path.expanduser(p('csv', '~/nav_test/results.csv').value)
        self.distance = p('distance', 1.5).value
        self.speed_limit = p('speed_limit', 20.0).value
        self.action_name = p('action_name', 'composer').value
        self.center_tree = p('center_tree', 'CenterCameraOnAruco').value
        self.step_timeout = p('step_timeout', 300.0).value
        self.scan_topic = p('scan_topic', '/scan_raw').value
        self.gt_topic = p('ground_truth_topic', '/ground_truth_odom').value
        self.world_file = p('world_file', os.path.join(
            get_package_share_directory('h_da_gazebo_worlds'), 'worlds', 'lab_room_aruco.world')).value
        self.map_frame = p('map_frame', 'map').value
        self.base_frame = p('base_frame', 'base_footprint').value
        self.collision_range = p('collision_range', 0.20).value
        self.xy_tolerance = p('xy_tolerance', 0.25).value
        self.yaw_tolerance = p('yaw_tolerance', 0.25).value
        self.start_tolerance_xy = p('start_tolerance_xy', 0.05).value
        self.start_tolerance_yaw = p('start_tolerance_yaw', 0.05).value

        self._lock = threading.Lock()
        self._gt = None
        self._joints = {}
        self._min_range = math.inf
        self._record_scan = False

        self.create_subscription(Odometry, self.gt_topic, self._on_gt, 10)
        self.create_subscription(LaserScan, self.scan_topic, self._on_scan, qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', self._on_joints, 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.client = ActionClient(self, ExecuteTree, self.action_name)

    # ---------------- Callbacks ----------------
    def _on_gt(self, msg):
        pose = msg.pose.pose
        with self._lock:
            self._gt = (pose.position.x, pose.position.y, yaw_from_quat(pose.orientation))

    def _on_scan(self, msg):
        if not self._record_scan:
            return
        valid = [r for r in msg.ranges if math.isfinite(r) and msg.range_min <= r <= msg.range_max]
        if valid:
            with self._lock:
                self._min_range = min(self._min_range, min(valid))

    def _on_joints(self, msg):
        with self._lock:
            for name, pos in zip(msg.name, msg.position):
                self._joints[name] = pos

    # ---------------- Helpers ----------------
    def ground_truth(self, timeout=10.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self._lock:
                if self._gt is not None:
                    return self._gt
            time.sleep(0.05)
        raise RuntimeError(f'no ground truth on {self.gt_topic}')

    def estimate(self, timeout=10.0):
        """Localisation estimate: map -> base_footprint (x, y, yaw)."""
        end = time.monotonic() + timeout
        last_error = None
        while time.monotonic() < end:
            try:
                t = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
                tr = t.transform
                return (tr.translation.x, tr.translation.y, yaw_from_quat(tr.rotation))
            except Exception as ex:  # noqa: BLE001 - tf2 raises several exception types
                last_error = ex
                time.sleep(0.1)
        raise RuntimeError(f'no TF {self.map_frame} -> {self.base_frame}: {last_error}')

    def execute_tree(self, tree, payload):
        """Send one ExecuteTree goal; returns (success, return_message, duration in s)."""
        self.get_logger().info(f'{tree}: payload "{payload}"')
        t0 = time.monotonic()
        goal = ExecuteTree.Goal(target_tree=tree, payload=payload)
        send_future = self.client.send_goal_async(goal)
        if not self._wait(send_future, 10.0):
            self.get_logger().error(f'{tree}: goal not answered')
            return False, '', time.monotonic() - t0
        handle = send_future.result()
        if not handle.accepted:
            self.get_logger().error(f'{tree}: goal rejected (server busy?)')
            return False, '', time.monotonic() - t0
        result_future = handle.get_result_async()
        if not self._wait(result_future, self.step_timeout):
            self.get_logger().error(f'{tree}: timeout after {self.step_timeout} s, cancelling')
            cancel = handle.cancel_goal_async()
            self._wait(cancel, 10.0)
            return False, '', time.monotonic() - t0
        result = result_future.result().result
        ok = result.node_status.status == NodeStatus.SUCCESS
        self.get_logger().info(
            f'{tree}: {"SUCCESS" if ok else "FAILURE"} "{result.return_message}"')
        return ok, result.return_message, time.monotonic() - t0

    @staticmethod
    def _wait(future, timeout):
        end = time.monotonic() + timeout
        while not future.done():
            if time.monotonic() > end:
                return False
            time.sleep(0.05)
        return True

    def check_start_pose(self, start):
        if not os.path.isfile(self.csv_path):
            return
        with open(self.csv_path, newline='') as f:
            rows = [r for r in csv.DictReader(f) if r.get('start_x')]
        if not rows:
            return
        ref = (float(rows[0]['start_x']), float(rows[0]['start_y']), float(rows[0]['start_yaw']))
        dxy = math.hypot(start[0] - ref[0], start[1] - ref[1])
        dyaw = abs(wrap(start[2] - ref[2]))
        if dxy > self.start_tolerance_xy or dyaw > self.start_tolerance_yaw:
            self.get_logger().warn(
                f'start pose differs from the first run: {dxy:.3f} m, {dyaw:.3f} rad '
                f'(now {start[0]:.3f}, {start[1]:.3f}, {start[2]:.3f}). Was the simulation reset?')

    # ---------------- Run ----------------
    def run(self):
        row = {c: None for c in COLUMNS}
        row.update(run=self.run_no, target_id=self.target_id,
                   stamp=time.strftime('%Y-%m-%d %H:%M:%S'), center_tree=self.center_tree)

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
            f'start (Gazebo): {start_true[0]:.3f}, {start_true[1]:.3f}, {start_true[2]:.3f}; '
            f'start (map): {start_est[0]:.3f}, {start_est[1]:.3f}, {start_est[2]:.3f}; '
            f'true goal: {goal[0]:.3f}, {goal[1]:.3f}, {goal[2]:.3f}')
        self.check_start_pose(start_true)

        self._record_scan = True
        aruco_payload = (f'target_id={self.target_id},offset=0.0;0.0;{self.distance};0.0;3.14159;0.0,'
                         'orientation_mode=planar')

        # 1. Search
        ok, msg, dt = self.execute_tree('SearchAruco', aruco_payload)
        row.update(search_ok=ok, t_search=dt)
        if ok:
            try:
                frame, gx, gy, gyaw = msg.split(';')
                if frame != self.map_frame:
                    self.get_logger().warn(f'search pose in frame "{frame}", expected "{self.map_frame}"')
                g = se2_compose(world_from_map, (float(gx), float(gy), float(gyaw)))
                row.update(goal_est_x=g[0], goal_est_y=g[1], goal_est_yaw=g[2],
                           goal_est_err_xy=math.hypot(g[0] - goal[0], g[1] - goal[1]))
            except ValueError:
                self.get_logger().error(f'cannot parse search pose "{msg}"')
                ok = False
        if not ok:
            row['failed_step'] = 'search'
            return self.finish(row)

        # 2. Navigate
        ok, _, dt = self.execute_tree('NavigateWithSpeedLimit',
                                      f'pose={msg},speed_limit={self.speed_limit}')
        nav = self.ground_truth()
        row.update(nav_ok=ok, t_nav=dt, nav_x=nav[0], nav_y=nav[1], nav_yaw=nav[2],
                   dist_to_goal_nav=math.hypot(nav[0] - goal[0], nav[1] - goal[1]),
                   yaw_err_nav=wrap(nav[2] - goal[2]))
        if not ok:
            row['failed_step'] = 'navigate'
            return self.finish(row)

        # 3. Centre the camera
        ok, _, dt = self.execute_tree(self.center_tree, aruco_payload)
        row.update(center_ok=ok, t_center=dt)
        if not ok:
            row['failed_step'] = 'center'

        # Final measurement (also after a failed centring: the robot is where it stopped)
        time.sleep(1.0)  # let the base and the localisation settle
        true = self.ground_truth()
        est = se2_compose(world_from_map, self.estimate())
        with self._lock:
            pan = self._joints.get('head_1_joint')
            tilt = self._joints.get('head_2_joint')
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
            'search_ok', 'nav_ok', 'center_ok', 'dist_to_goal', 'yaw_err', 'bearing_err',
            'loc_err_xy', 'loc_err_yaw', 'min_scan_range', 'collision', 'success'))
        self.get_logger().info(f'run {self.run_no} (ID {self.target_id}): {summary}')
        self.get_logger().info(f'row appended to {self.csv_path}')
        return bool(row['success'])


def main():
    rclpy.init()
    node = NavigationTestRun()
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
