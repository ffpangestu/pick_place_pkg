# h_da_gazebo_worlds

H-DA robotics lab environment for the TIAGo Gazebo simulation (tiago_simulation).

## Contents

- `worlds/`: `lab_room`, `lab_room_aruco`, `lab_room_full`, `lab_room_full_bb`, `lab_room_tables`
- `models/`: lab room, boxes and ArUco markers (`DICT_6X6_250`, IDs 0–3, 0.16 m)

`lab_room_aruco` is the test environment of the report (Figure 6): marker ID 1 marks the
pick table, ID 0 the can, ID 3 the home position and ID 2 the place table. The model
`aruco_marker_250_6x6_N` shows ArUco ID N−1.

## Usage

The worlds and models are installed to `share/h_da_gazebo_worlds`. Sourcing the workspace adds `share/h_da_gazebo_worlds/models` to `GAZEBO_MODEL_PATH` and `GZ_SIM_RESOURCE_PATH`, so no manual copying into `pal_gazebo_worlds` is needed.

```bash
ros2 launch bt_composer simulation.launch.xml                       # lab_room_aruco
ros2 launch bt_composer simulation.launch.xml world:=lab_room_full
```

or directly with tiago_gazebo (pass the full path of the world):

```bash
ros2 launch tiago_gazebo tiago_gazebo.launch.py is_public_sim:=True navigation:=True slam:=True moveit:=True \
  world_name:=$(ros2 pkg prefix h_da_gazebo_worlds)/share/h_da_gazebo_worlds/worlds/lab_room_full.world
```

Use `slam:=True`. Without SLAM, Nav2 looks up a saved map under `pal_maps/maps/<world_name>`, and none exists for these worlds.

If the LiDAR is not working, replace "gpu_lidar" with "lidar" in `pal_urdf_utils/urdf/laser/sick_tim551_laser.gazebo.xacro`.

### RViz2

```bash
ros2 launch tiago_moveit_config moveit_rviz.launch.py
```
