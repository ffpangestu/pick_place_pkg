^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package pick_place_pkg
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

1.0.0 (2026-12-04)
------------------
State of the final IFP report. Everything not described in the report was removed.

* All packages: version 1.0.0, license Apache-2.0, one maintainer name, package format 3 header.
* pick_place_utils: removed (blind driver, obstacle check, image saver).
* bt_composer:

  * Removed BT Nodes: CalibrateFromMotion, DebugPose, MoveTorso.
  * GripFinRay merged into Grip: new port max_opening (d_max, default 0.08 m).
  * Removed trees: Composition, GripperTest, NaviToPoseTest, NaviSpeedLimitTest, SpinDetectTest.
  * Removed the static test executable pick_and_place_client and the scripts
    resource_test_*.py and spin_calibration.py.
  * CMakeLists: plugins built in one loop, grouped by report section; unused dependencies removed.
  * All headers use #pragma once.

* aruco_pose: executable select_transform_pose_node renamed to select_transform_pose;
  new launch file aruco_pose.launch.py (replaces bt_composer/launch/aruco_pose_launcher.launch.xml).
* Contributors: Firstka Pangestu

0.1.0 (2026-05-30)
------------------
* pick_place_pkg: Refactoring the package according to the TIAGo ROS2 package hierarchy.
* h_da_gazebo_worlds: 
  * Added Readme.
  * models:
    * karton: NEW
  * worlds:
    * lab_room_full_bb.world: NEW
    * lab_room_full.world: Reorient the room and lower the tables
* Contributors: Firstka Pangestu

0.0.1 (2026-05-30)
------------------
* Initial commit of pick_place_pkg
* Contributors: Firstka Pangestu
