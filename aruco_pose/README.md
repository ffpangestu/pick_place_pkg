# aruco_pose

ArUco marker perception (report Sections 3.5.1 and 3.5.2). It contains two nodes:

1. **Detect** (`get_aruco_pose`): ROS2 Action server `/get_aruco_pose`. An empty goal triggers one detection on the latest camera image. The result lists all detected marker IDs with their poses **in the camera frame**.
2. **Select and Transform** (`select_transform_pose`): ROS2 Service `/select_transform_pose`. It selects the **nearest** marker with the requested ID, applies the position offset in the **marker frame** (x/y in the marker plane, z along its normal), transforms the shifted pose into the target frame (tf2, 0.5 s timeout) and sets the orientation according to `orientation_mode` (see below).

## Interfaces

- `action/GetArucoPose.action`: empty goal; result `success`, `message`, `ids[]`, `poses[]` (PoseStamped, camera frame)
- `srv/SelectTransform.srv`: request `ids[]`, `poses[]`, `target_id`, `target_frame_id`, `offset` (Pose: position in the marker frame, orientation = rotation relative to the resulting pose, all-zero quaternion = none), `orientation_mode`; response `success`, `message`, `pose` (PoseStamped in `target_frame_id`)

`orientation_mode` (empty = `grasp`):

| Mode | Resulting orientation | Use |
|---|---|---|
| `grasp` | TIAGo top grasp (pose of `arm_tool_link`): gripper direction (tool x axis) pointing down, fingers closing (tool z axis) along the marker x axis, then the offset rotation | arm approach (`MoveArmPointToPoint`) |
| `marker` | marker orientation in the target frame, then the offset rotation | any pose relative to the marker |
| `planar` | heading = horizontal direction of the z axis of the `marker` result (roll = pitch = 0), position z = 0 | base pose for Nav2 `NavigateToPose` |

An unknown mode returns `success = false`. The marker frame has z out of the marker plane and y up. For a wall marker, `offset` position `0;0;d` puts the pose d metres in front of the wall and a rotation of 180° about the marker y axis (`0;0;d;0;3.14159;0`) turns the heading to face the wall. A pure yaw (rotation about z) does not change the heading in this mode.

If several markers share the target ID, the one closest to the camera is selected; on equal distance, the first entry wins. `success` is false if the ID is not present or the transform fails (`message` starts with "Transform failed").

## Parameters (`config/aruco_params.yaml`, node `get_aruco_pose`)

- `marker_size`: side length of the black marker square in metres (sim marker model: 0.16)
- `dictionary`: OpenCV ArUco dictionary name, e.g. `DICT_6X6_250`
- `image_topic`: RGB image topic
- `camera_info_topic`: camera intrinsics topic

## Run

Both nodes (started by `bt_composer/launch/simulation.launch.xml`):

```bash
ros2 launch aruco_pose aruco_pose.launch.py            # use_sim_time:=true by default
```

or one at a time:

```bash
ros2 launch aruco_pose get_aruco_pose.launch.py
ros2 launch aruco_pose select_transform_pose.launch.py

ros2 action send_goal /get_aruco_pose aruco_pose/action/GetArucoPose "{}"
```
