# Comment run PACKAGES

## LANCER UN PACKAGE 
### TEST
```bash
cd ~/ros2_workspaces/ros2_ws_micro-ros/
source install/setup.bash
ros2 run test_microros_pc test_microros_listener

```

## CREER UN PACKAGE C++
```bash
cd ~/ros2_workspaces/ros2_ws_micro-ros/src
ros2 pkg create ld06 \
  --build-type ament_cmake \
  --dependencies rclcpp sensor_msgs std_msgs
cd ~/ros2_workspaces/ros2_ws_micro-ros/

# Build
colcon build

# Sourcer l'environnement
source install/setup.bash
```

## MAG
```bash
cd ~/ros2_workspaces/ros2_ws_micro-ros/
source install/setup.bash
ros2 run heading_ekf heading_ekf_node
```
```bash
ros2 topic echo /heading_deg
```

## SLAM
```bash
cd ~/ros2_workspaces/ros2_ws_micro-ros/
source install/setup.bash
ros2 launch ldlidar_node ldlidar_slam.launch.py
```
