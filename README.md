# pick_place_pkg

ROS 2 (Humble) pick-and-place stack for the TIAGo robot, as described in the IFP report
(*Bericht IFP*). Behaviour trees (BehaviorTree.CPP / BehaviorTree.ROS2) compose arm
manipulation with MoveIt2, ArUco marker perception and Nav2 navigation into the
RoboCup@Home-style *Pick and Place* task. All nodes are configured for the Gazebo
simulation (`use_sim_time = true`).

## Packages

| Package | Contents |
|---|---|
| `pick_place_pkg/` | Metapackage: depends on all packages below |
| `bt_composer/` | Tree execution server, BT Nodes (plugins), behaviour trees, launch files, measurement scripts |
| `aruco_pose/` | ArUco detection action server (`/get_aruco_pose`) and select-and-transform service (`/select_transform_pose`) |
| `h_da_gazebo_worlds/` | H-DA lab worlds and models; `lab_room_aruco` is the test environment of the report |

Every package uses the same folder layout (report Section 3.2): `behavior_trees/`,
`config/`, `launch/`, `src/`, `include/`, `action/`/`srv/`, `models/`, `worlds/` and,
for the measurement scripts, `scripts/`.

## Report to code

| Report section | Implementation |
|---|---|
| 3.3.1 Approach (point-to-point) | BT Node `MoveArmPointToPoint` |
| 3.3.2 Lift and Place (linear) | BT Node `MoveArmCartesian` |
| 3.3.3 Retreat (predefined motion) | BT Node `PlayMotion` (PlayMotion2) |
| 3.3.4 Grip, 3.4 fin-ray gripper | BT Node `Grip` (port `max_opening` = d_max of the gripper in use) |
| 3.5.1 Detect | ROS2 Node `get_aruco_pose`, BT Node `DetectAruco` |
| 3.5.2 Select and Transform Pose | ROS2 Node `select_transform_pose`, BT Node `SelectTransformPose` |
| 3.5.3 Search | Trees `SearchAruco`, `Look`; BT Nodes `MoveHead`, `Spin` |
| 3.5.4 Centre | Trees `CenterCameraAndExecute`, `CenterCameraOnAruco`, `CenterCameraOnArucoIterative`; BT Nodes `CenterCamera`, `IsCameraCenteredOnAruco` |
| 3.6 Navigation | Tree `NavigateWithSpeedLimit`; BT Nodes `NavigateToPose`, `SetSpeedLimit` |
| 3.7 Tree composition | ROS2 Node `bt_composer_node` (action `composer`), BT Node `ExecuteTree` |
| 4.3 Centring test (Table 2) | `scripts/center_camera_test_*.py` |
| 4.4 Navigation trees (Table 3) | Trees `NavigationTest`, `ApproachAruco`, `ApproachArucoStepwise`; BT Nodes `IsPoseWithinTolerance`, `StepTowardPose`; `scripts/navigation_test_*.py`, `scripts/approach_test_*.py` |
| 4.5 Full tree | Trees `PickAndPlace`, `SearchAndApproachArucoStepwise`, `PickAruco`, `PlaceObject` |

See [bt_composer/README.md](bt_composer/README.md) for the BT Nodes, trees and tests.

## Build

From the workspace root. BehaviorTree.CPP and BehaviorTree.ROS2 must be in the same
workspace (report Section 3.2). Keep the parallelism low: the MoveIt-based BT plugins need
a lot of memory.

```bash
MAKEFLAGS=-j1 colcon build --symlink-install --parallel-workers 1 \
  --packages-select aruco_pose h_da_gazebo_worlds bt_composer pick_place_pkg
source install/setup.bash
```

## Run (simulation)

```bash
ros2 launch bt_composer simulation.launch.xml   # world lab_room_aruco
```

This starts Gazebo with TIAGo (MoveIt2, Nav2 with SLAM), the two tree execution servers
and the ArUco nodes. Then run a tree, e.g. the full task (report Section 4.5):

```bash
ros2 action send_goal /composer btcpp_ros2_interfaces/action/ExecuteTree "{target_tree: PickAndPlace}"
```

## License

Apache License 2.0, see [LICENSE](LICENSE).
