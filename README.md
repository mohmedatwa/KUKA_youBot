# KUKA youBot

ROS2 packages for the KUKA youBot mobile manipulator: description, bringup, control, MoveIt, and navigation.

## Packages

- `youbot_description` – robot model (URDF/Xacro)
- `youbot_bringup` – launch files
- `youbot_controller` – base and arm controllers
- `youbot_moveit` – MoveIt arm planning config
- `youbot_navigation` – base navigation
- `youbot_utils` – helper nodes and scripts

## Build

```bash
cd ~/ros_ws/src
git clone https://github.com/mohmedatwa/KUKA_youBot.git
cd ~/ros_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Author

[mohmedatwa](https://github.com/mohmedatwa)
