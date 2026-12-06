# bt_composer

Tree execution server, BT Nodes and behaviour trees of the TIAGo pick-and-place stack, built on [BehaviorTree.ROS2](https://github.com/BehaviorTree/BehaviorTree.ROS2).

## Execution servers

`bt_composer_node` is a `BT::TreeExecutionServer`. It loads the BT Node plugins and all tree XML files listed in `config/bt_composer.yaml`, and executes a tree on request through the ROS2 Action `btcpp_ros2_interfaces/action/ExecuteTree`.

`launch/bt_composer.launch.xml` starts two instances:

| Node | Action | Groot2 port | Use |
|---|---|---|
| `bt_action_server` | 1667 | use-case trees, e.g. `PickAndPlace` |
| `bt_main_server` | 1669 | trees that call sub-trees with `ExecuteTree` (`NavigationTest`) |

A server runs one tree at a time and rejects new goals while a tree is running. A tree that uses `ExecuteTree` must therefore call its sub-trees on the *other* server, and `ExecuteTree` only works one level deep. `ExecuteTree` also returns only a string (`return_message`, `frame_id;x;y;yaw` for `result_pose`), so other outputs such as the detections don't come back to the caller. The composition therefore uses `<SubTree>`, which runs in the same tree and server and passes values through ports. `ExecuteTree` remains an additional feature, e.g. to start a top-level tree from outside.

## Behaviour trees (`behavior_trees/`)

| Tree ID | File | Purpose |
|---|---|---|
| `SearchAruco` | `search_aruco.xml` | head pan 0 / ±0.7 rad, then base turns of 0.785 rad, until the target marker is detected |
| `Look` | `look.xml` | move the head, detect, select and transform the marker pose into `map` |
| `CenterCameraAndExecute` | `center_camera_and_execute.xml` | `CenterCamera` → `MoveHead` (pan 0, tilt) → `Spin` |
| `CenterCameraOnAruco` | `center_camera_on_aruco.xml` | open-loop centring from one detection |
| `CenterCameraOnArucoIterative` | `center_camera_on_aruco_iterative.xml` | centring with `IsCameraCenteredOnAruco` feedback (≤ 8 passes) |
| `NavigateWithSpeedLimit` | `navigate_with_speed_limit.xml` | set the Nav2 speed limit, navigate, lift the limit (also on failure) |
| `NavigationTest` | `navigation_test.xml` | straightforward tree: search → navigate → centre, via `ExecuteTree` (run on `/composer_main`) |
| `ApproachAruco` | `approach_aruco.xml` | iterative tree: search → goal reached? → navigate (≤ 4 passes) |
| `ApproachArucoStepwise` | `approach_aruco_stepwise.xml` | stepwise tree: search → centre → goal reached? → 1 m step (≤ 12 passes) |
| `SearchAndApproachArucoStepwise` | `search_and_approach_aruco_stepwise.xml` | `SearchAruco` followed by `ApproachArucoStepwise` |
| `PickAruco` | `pick_aruco.xml` | prepare_grasp → detect → grasp pose above the marker → point-to-point → linear down → grip 40 % → linear up → home |
| `PlaceObject` | `place_object.xml` | prepare_grasp → point-to-point → linear down → release → linear up → home |
| `PickAndPlace` | `pick_and_place.xml` | the full task |

## Pick-and-place task

`PickAndPlace` runs the whole task as one `Sequence` of `<SubTree>` calls on the `composer` server; the parameters of every step are ports of the sub-tree in the XML:

1. `SearchAndApproachArucoStepwise` to marker ID 1 (pick table), offset 1.1 m, tolerance 0.25 m / 0.25 rad
2. `MoveHead` tilt −0.97 rad onto the table, then `CenterCameraOnArucoIterative` on the can marker ID 0 (tolerances 0.1 / 0.2 rad)
3. `PickAruco` at ID 0
4. `SearchAndApproachArucoStepwise` to the home marker ID 3, offset 1.0 m, tolerance 0.35 m / 0.35 rad
5. `SearchAndApproachArucoStepwise` to marker ID 2 (place table), offset 1.0 m, tolerance 0.35 m / 0.35 rad
6. `PlaceObject`

`PickAruco` takes `target_id` as input and does not search: the marker must already be in view.

```bash
ros2 action send_goal /composer btcpp_ros2_interfaces/action/ExecuteTree "{target_tree: PickAndPlace}"
ros2 action send_goal /composer btcpp_ros2_interfaces/action/ExecuteTree "{target_tree: PickAruco, payload: 'target_id=0'}"
ros2 action send_goal /composer btcpp_ros2_interfaces/action/ExecuteTree "{target_tree: PlaceObject}"
```

With a headless launch, check in the launch log that all controllers (arm, gripper, head, torso, mobile base) were activated; an inactive `torso_controller` makes `PlayMotion` fail in `PickAruco`.

## BT Nodes

One plugin library per BT Node (`src/<name>.cpp` → `share/bt_composer/bt_plugins/lib<name>_plugin.so`). Every ROS BT Node needs its `action_name` / `service_name` / `topic_name` port set in the XML.

| BT Node | ROS2 interface | Ports |
|---|---|---|
| `MoveArmPointToPoint` | Action `arm_controller/follow_joint_trajectory` (MoveIt `plan()`) | `target_pose` (PoseStamped, optional) **or** `x y z roll pitch yaw`; `current_eef_pose` (in/out) |
| `MoveArmCartesian` | Action `arm_controller/follow_joint_trajectory` (MoveIt `computeCartesianPath()`, ≥ 95 % of the path) | `dx dy dz`; `current_eef_pose` (in/out) |
| `PlayMotion` | Action `play_motion2` | `move_name` (e.g. `home`, `prepare_grasp`) |
| `Grip` | Action `gripper_controller/follow_joint_trajectory` | `opening` (%, clamped to 0–100), `max_opening` (d_max in m, default 0.08 for the TIAGo gripper; set the calibrated value for the fin-ray gripper) |
| `DetectAruco` | Action `get_aruco_pose` | `ids`, `poses` (out, camera frame) |
| `SelectTransformPose` | Service `select_transform_pose` | `ids poses target_id target_frame_id`; `offset` (Pose, `x;y;z[;roll;pitch;yaw]`) or `offset_x/y/z`, `offset_roll/pitch/yaw`; `orientation_mode` (`grasp` default, `marker`, `planar` for Nav2); `pose` (out) |
| `MoveHead` | Action `head_controller/follow_joint_trajectory` | `pan tilt` (rad) |
| `Spin` | Action `spin` (Nav2) | `target_yaw` (rad), `duration` (s) |
| `CenterCamera` | none (computation) | `pose` (marker as PoseStamped in `torso_lift_link`), `tilt_min tilt_max` (rad); `spin_yaw`, `tilt` (out) |
| `IsCameraCenteredOnAruco` | none (condition) | `pose` (marker in the camera optical frame), `tolerance_h tolerance_v` (rad, default 0.05); `centering_error`, `centering_error_h`, `centering_error_v` (out). SUCCESS if \|atan2(x, z)\| ≤ tolerance_h and \|atan2(y, z)\| ≤ tolerance_v |
| `NavigateToPose` | Action `navigate_to_pose` (Nav2) | `pose` (PoseStamped; literal `x;y;yaw`, `frame;x;y;yaw`, `x;y;z;roll;pitch;yaw` or `frame;x;y;z;roll;pitch;yaw`, default frame `map`) |
| `SetSpeedLimit` | Topic `speed_limit` (`nav2_msgs/SpeedLimit`) | `speed_limit`, `percentage` |
| `IsPoseWithinTolerance` | none (condition) | `pose` (goal in `base_footprint`), `xy_tolerance` (m), `yaw_tolerance` (rad). Independent of the localisation |
| `StepTowardPose` | tf only | `goal`, `step_distance` (m, default 1.0), `global_frame`, `robot_frame`; `step_pose`, `remaining`, `is_final` (out) |
| `ExecuteTree` | Action `composer` (ExecuteTree) | `tree_id`, `payload`; `return_message` (out) |

`include/bt_composer/pose_conversion.hpp` provides the string conversions for `Pose` / `PoseStamped` ports. Every header with such a port must include it.

## Camera centring: open loop vs. iterative

`CenterCameraOnAruco` centres the camera on a marker once (base rotation by `Spin`, tilt by `MoveHead`) and does not check the result. `CenterCameraOnArucoIterative` does the same first centring, then runs a feedback loop: it waits 1 s for the base to settle, detects the marker again, checks `IsCameraCenteredOnAruco` and, if the marker isn't centred, centres again from the fresh detection (at most 8 passes).

Metric: the angle between the optical axis and the marker centre, from the marker position in the camera optical frame. `err_h = atan2(x, z)` is horizontal, mostly the spin error; `err_v = atan2(y, z)` is vertical, mostly the bias of the geometric tilt model in `CenterCamera`. The loop corrects `err_h`, because the spin is recomputed from each detection; it does not correct `err_v`, which is why `PickAndPlace` uses a looser `tolerance_v`.

The main disturbance is the rotation of the base: Nav2 Spin stops at ≥ 0.4 rad/s (`min_rotational_vel`) and the base controller decelerates at only 1.05 rad/s², so the base coasts after Spin reports success. A 0.3 rad Spin turns about 0.45 rad, and even a 0.05 rad correction turns about 0.08 rad (Gazebo ground truth).

## Simulation tests (`scripts/`)

The scripts send the trees to the `composer` server and measure against the Gazebo ground truth (`/ground_truth_odom`). Marker poses are read from the `<state>` block of `lab_room_aruco.world` at every run: save the world after moving a marker. Model `aruco_marker_250_6x6_N` shows ArUco ID N−1.

Centring test: one run turns the base by `base_yaw`, runs `SearchAruco`, then the centring tree, and measures the error before and after with `/get_aruco_pose`.

```bash
ros2 run bt_composer center_camera_test_run.py --ros-args \
    -p tree:=CenterCameraOnAruco -p target_id:=1 -p run:=1 -p base_yaw:=0.6
ros2 run bt_composer center_camera_test_summary.py ~/center_test/results.csv
```

Navigation trees: the straightforward tree is measured with `navigation_test_run.py`, which sends the three sub-trees of `NavigationTest` one after the other. The iterative and stepwise trees are measured with `approach_test_run.py`; `approach_test_batch.py` relaunches a headless simulation for every run and resumes from the CSV.

```bash
ros2 run bt_composer navigation_test_run.py --ros-args -p target_id:=1 -p run:=1
ros2 run bt_composer approach_test_batch.py
ros2 run bt_composer approach_test_summary.py --latex   # baseline: ~/nav_test/results_calibrated.csv
```

## Folder structure

- `behavior_trees/`: tree XML files
- `config/`: server parameters (`bt_composer.yaml`)
- `include/bt_composer/`, `src/`: BT Nodes and the server (`bt_composer.cpp`)
- `launch/`: `simulation.launch.xml` (Gazebo + servers + ArUco nodes), `bt_composer.launch.xml` (servers only)
- `scripts/`: measurement scripts of the simulation tests
