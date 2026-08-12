# aruco_pose

A minimal ROS 2 package that provides an action server for estimating the pose of an ArUco marker from a camera image.

## Overview

`aruco_pose` exposes a ROS 2 action interface, `GetArucoPose`, which accepts an image stream and returns the detected marker pose relative to a target frame. It is designed to be used as a perception component in manipulation or pick-and-place pipelines.

## What it does

The package:

- subscribes to a camera topic and camera info topic
- detects ArUco markers using OpenCV
- estimates the marker pose in 3D
- publishes the result through a ROS 2 action server

## Package contents

- `action/GetArucoPose.action` – action definition
- `src/get_aruco_pose.cpp` and `src/get_aruco_pose_node.cpp` – implementation of the action server
- `config/aruco_params.yaml` – default parameters for marker size, marker ID, topics, and target frame
- `launch/get_aruco_pose.launch.py` – launch file for starting the node

## Parameters

The node uses the following configurable parameters (from `config/aruco_params.yaml`):

- `marker_size`: size of the ArUco marker in meters
- `marker_id`: ID of the marker to detect
- `image_topic`: input image topic
- `camera_info_topic`: camera calibration topic
- `target_frame`: reference frame for the returned pose

## Build

From your ROS 2 workspace root:

```bash
colcon build --packages-select aruco_pose
source install/setup.bash
```

## Run

Launch the action server with:

```bash
ros2 launch aruco_pose get_aruco_pose.launch.py
```

You can also override the config file if needed:

```bash
ros2 launch aruco_pose get_aruco_pose.launch.py config_file:=/path/to/your/aruco_params.yaml
```

## Action usage

The package exposes the `aruco_pose/GetArucoPose` action. You can send a goal using:

```bash
ros2 action send_goal /get_aruco_pose aruco_pose/action/GetArucoPose "{}"
```

The exact action interface is defined in `action/GetArucoPose.action`.
