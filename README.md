# pick_place_pkg

ROS 2 (Humble) pick-and-place stack for the PAL TIAGo robot. Behaviour trees
(BehaviorTree.CPP / BehaviorTree.ROS2) compose arm manipulation with MoveIt 2, ArUco marker
perception and Nav2 navigation into a RoboCup@Home-style *Pick and Place* task: find the
pick table, drive to it, grasp a can, carry it to the place table and put it down.
All nodes are configured for the Gazebo simulation (`use_sim_time = true`).

## Packages

| Package | Contents |
|---|---|
| `pick_place_pkg/` | Metapackage: depends on all packages below |
| `bt_composer/` | Tree execution server, BT Nodes (plugins), behaviour trees, launch files, measurement scripts |
| `aruco_pose/` | ArUco detection action server (`/get_aruco_pose`) and select-and-transform service (`/select_transform_pose`) |
| `h_da_gazebo_worlds/` | H-DA lab worlds and models; `lab_room_aruco` is the pick-and-place test environment |

## How it works

| Building block | Implementation |
|---|---|
| Arm motion | BT Nodes `MoveArmPointToPoint` (MoveIt planning to a pose), `MoveArmCartesian` (straight-line moves), `PlayMotion` (predefined motions such as `home`) |
| Gripper | BT Node `Grip` (TIAGo gripper or a fin-ray gripper via `max_opening`) |
| Marker detection | `aruco_pose` node `get_aruco_pose`, BT Node `DetectAruco` |
| Marker selection and transform | `aruco_pose` node `select_transform_pose`, BT Node `SelectTransformPose` |
| Search | Trees `SearchAruco`, `Look`; BT Nodes `MoveHead`, `Spin` |
| Camera centring | Trees `CenterCameraOnAruco`, `CenterCameraOnArucoIterative`; BT Nodes `CenterCamera`, `IsCameraCenteredOnAruco` |
| Navigation | Trees `NavigateWithSpeedLimit`, `ApproachAruco`, `ApproachArucoStepwise`; BT Nodes `NavigateToPose`, `SetSpeedLimit`, `IsPoseWithinTolerance`, `StepTowardPose` |
| Tree execution | `bt_composer_node` (action `/composer`), BT Node `ExecuteTree` |
| Full task | Trees `PickAndPlace`, `SearchAndApproachArucoStepwise`, `PickAruco`, `PlaceObject` |

See [bt_composer/README.md](bt_composer/README.md) for the BT Nodes, trees and simulation
tests, and [aruco_pose/README.md](aruco_pose/README.md) for the perception interfaces.

## Prerequisites

- ROS 2 Humble
- TIAGo simulation (`tiago_simulation`, which brings `tiago_gazebo`, MoveIt 2, Nav2 and PlayMotion2)
- [BehaviorTree.CPP](https://github.com/BehaviorTree/BehaviorTree.CPP) and
  [BehaviorTree.ROS2](https://github.com/BehaviorTree/BehaviorTree.ROS2), built from source in
  the same workspace
- OpenCV with the ArUco module (`libopencv-dev`)

## Build

From the workspace root. Keep the parallelism low: the MoveIt-based BT plugins need a lot of
memory.

```bash
MAKEFLAGS=-j1 colcon build --symlink-install --parallel-workers 1 \
  --packages-select aruco_pose h_da_gazebo_worlds bt_composer pick_place_pkg
source install/setup.bash
```

## Run (simulation)

```bash
ros2 launch bt_composer simulation.launch.xml   # world lab_room_aruco
```

This starts Gazebo with TIAGo (MoveIt 2, Nav2 with SLAM), the two tree execution servers
and the ArUco nodes. Then run a tree, e.g. the full task:

```bash
ros2 action send_goal /composer btcpp_ros2_interfaces/action/ExecuteTree "{target_tree: PickAndPlace}"
```

## License

Apache License 2.0, see [LICENSE](LICENSE).
