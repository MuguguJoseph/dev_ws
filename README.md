# dev_ws
Prerequisites

Before starting, ensure you have:

A working ROS2 (Humble/Foxy/Galactic, etc.) environment installed.

Proper network access to the robot at IP address 172.16.40.20.

Git and colcon installed:

sudo apt install git python3-colcon-common-extensions

1. Clone and Build dev_ws

Open a terminal and clone the repository:

git clone <your-repository-link> dev_ws


Navigate into the workspace:

cd dev_ws


Build the workspace:

colcon build


Source the workspace in all terminals:

source install/setup.bash

2. Run the Nodes from dev_ws

You will need three terminals for this section.

Terminal 1 – Launch MoveIt with XArm
cd dev_ws
source install/setup.bash
ros2 launch xarm_moveit_config xarm7_moveit_realmove.launch.py add_gripper:=true robot_ip:=172.16.40.20

Terminal 2 – Run Planning Scene Updater
cd dev_ws
source install/setup.bash
ros2 run moveit_nodes_pkg update_planning_scene_node

Terminal 3 – Run Pick and Place Node
cd dev_ws
source install/setup.bash
ros2 run moveit_nodes_pkg pick_and_place_xarm

3. Clone, Build, and Run from ros2_ws

After the above nodes are running successfully, proceed as follows:

Open a new terminal and clone the second workspace:

git clone <your-repository-link> ros2_ws


Navigate into the workspace:

cd ros2_ws


Build the workspace:

colcon build


Source the workspace:

source install/setup.bash


Run the node:

ros2 run minimal_opcua_test min_write_jointstates4

4. Order of Execution Summary
Step	Workspace	Terminal	Command
1	dev_ws	1	ros2 launch xarm_moveit_config xarm7_moveit_realmove.launch.py add_gripper:=true robot_ip:=172.16.40.20
2	dev_ws	2	ros2 run moveit_nodes_pkg update_planning_scene_node
3	dev_ws	3	ros2 run moveit_nodes_pkg pick_and_place_xarm
4	ros2_ws	4	ros2 run minimal_opcua_test min_write_jointstates4