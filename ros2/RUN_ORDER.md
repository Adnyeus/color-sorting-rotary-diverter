# Build and run order (ROS 2 Lyrical, Gazebo Sim, RViz2)

Tested on Ubuntu 26.04 under WSL 2 with ROS 2 Lyrical. Every terminal needs ROS sourced first.

## 0. Put the package in a workspace

```bash
mkdir -p ~/ros2_ws/src
cp -r ros2/itr_project_model ~/ros2_ws/src/
```

## 1. Build and source

```bash
cd ~/ros2_ws
source /opt/ros/lyrical/setup.bash
colcon build --packages-select itr_project_model
source install/setup.bash
```

## 2. RViz2: model and TF check (terminal A)

```bash
QT_QPA_PLATFORM=xcb LIBGL_ALWAYS_SOFTWARE=1 ros2 launch itr_project_model display.launch.py
```

Move `arm_joint` with the joint_state_publisher_gui slider. The URDF angle is the negative of the firmware angle (0 to 1.6 rad here is 0 to about −90° on the rig).

## 3. Node graph (terminal B)

```bash
ros2 node list
ros2 topic list
QT_QPA_PLATFORM=xcb LIBGL_ALWAYS_SOFTWARE=1 ros2 run rqt_graph rqt_graph
```

In rqt_graph choose "Nodes/Topics (all)", untick Debug and Unreachable, then Refresh.

## 4. Gazebo sorting demo (one terminal)

```bash
ros2 launch itr_project_model sweep_demo.launch.py
```

This starts Gazebo Sim with `worlds/itr_world_sort.sdf`, spawns `urdf/ITR_projectModel_gazebo.urdf`, bridges `/arm_cmd` and `/joint_states`, and runs `scripts/sweep_sequence.py`: red to 90°, yellow to 50°, black to 30° (URDF angles), repeated. Ctrl+C stops it.

## 5. Static world with three blocks (optional)

Terminal 1:

```bash
export GZ_SIM_RESOURCE_PATH="$GZ_SIM_RESOURCE_PATH:$HOME/ros2_ws/install/itr_project_model/share"
QT_QPA_PLATFORM=xcb LIBGL_ALWAYS_SOFTWARE=1 ros2 launch ros_gz_sim gz_sim.launch.py \
  gz_args:="-r $(ros2 pkg prefix itr_project_model)/share/itr_project_model/worlds/itr_world.sdf"
```

Terminal 2:

```bash
ros2 run ros_gz_sim create -world itr_world -name itr_project -z 0.18 \
  -file "$(ros2 pkg prefix itr_project_model)/share/itr_project_model/urdf/ITR_projectModel.urdf"

spawn_block () {
  local name="$1" x="$2" y="$3" z="$4" r="$5" g="$6" b="$7"
  ros2 run ros_gz_sim create -world itr_world -name "$name" -x "$x" -y "$y" -z "$z" \
    -string "<sdf version=\"1.8\"><model name=\"${name}\"><link name=\"link\"><inertial><mass>0.02</mass><inertia><ixx>2.1e-6</ixx><iyy>2.1e-6</iyy><izz>2.1e-6</izz></inertia></inertial><collision name=\"c\"><geometry><box><size>0.025 0.025 0.025</size></box></geometry></collision><visual name=\"v\"><geometry><box><size>0.025 0.025 0.025</size></box></geometry><material><ambient>${r} ${g} ${b} 1</ambient><diffuse>${r} ${g} ${b} 1</diffuse></material></visual></link></model></sdf>"
}
spawn_block block_red    0.12 -0.05 0.18 0.85 0.25 0.25
spawn_block block_yellow 0.12  0.05 0.18 0.95 0.75 0.10
spawn_block block_black  0.08  0.05 0.18 0.08 0.08 0.08
```

## 6. Topic checks (optional)

```bash
gz topic -l
ros2 topic list
timeout 5 ros2 topic echo /joint_states
```
