# h_da_gazebo_worlds

H-DA robotics lab environment for tiago_simulation gazebo.

## Usage
1. Clone and Install tiago_simulation. Follow the guide: https://github.com/pal-robotics/tiago_simulation#setup
2. Copy and paste the .world from `h_da_gazebo_worlds/worlds` into `pal_gazebo_worlds/worlds`
3. Dont forget to colcon build & source

## Demo
### gazebo: 
    ros2 launch tiago_gazebo tiago_gazebo.launch.py is_public_sim:=True navigation:=True slam:=True world_name:=lab_room_full
    
If lidar not working replace "gpu_lidar" to "lidar" in `pal_urdf_utils/urdf/laser/sick_tim551_laser.gazebo.xacro`
### rviz2: 
    ros2 launch tiago_moveit_config moveit_rviz.launch.py