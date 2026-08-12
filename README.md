# pick_place_pkg

A ROS 2 pick-and-place demonstration stack for manipulator and gripper experiments. The repository combines Behavior Tree execution, MoveIt-based arm motion, ArUco marker perception, and Gazebo simulation assets into a single, reusable setup for testing object manipulation workflows.

## Overview

This package is organized as a lightweight robotics demo workspace with the following goals:

- execute pick-and-place tasks through Behavior Trees
- control a robot arm with joint-space and Cartesian motion
- interact with a gripper through action-based interfaces
- estimate object pose from ArUco markers
- run the stack in simulation using Gazebo worlds and models

## Repository structure

- `pick_place_pkg/` – meta-package entry point for the overall stack
- `bt_pick_place_scripts/` – Behavior Tree nodes, plugins, launch files, and example trees
- `aruco_pose/` – ArUco marker pose action server
- `h_da_gazebo_worlds/` – Gazebo worlds and models used for simulation

## Key capabilities

- Behavior Tree-based task orchestration using `behaviortree_ros2`
- Arm motion primitives for:
  - joint-space planning
  - Cartesian motion
  - navigation and head motion
- Gripper control actions for opening/closing the hand
- ArUco-based object localization for perception-driven manipulation
- Example behavior trees under `bt_pick_place_scripts/behavior_trees/`

## Example usage

The repository includes example behavior trees for:

- gripper testing
- arm motion testing
- object pose retrieval
- navigation and manipulation workflows

These examples are intended as a starting point for adapting the stack to your own robot or simulation environment.

## License

This project is distributed under the Apache License 2.0.