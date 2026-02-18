# Foxglove Bridge Launch Instructions
```bash
ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:=8765
```
# RViz
```bash
source /opt/ros/humble/setup.bash
rviz2

```
ROBOT DESCRIPTION
=================
```bash
cd ~/ros2_workspaces/ros2_ws_micro-ros/
source install/setup.bash
ros2 launch my_robot_description display_robot.launch.py
```

