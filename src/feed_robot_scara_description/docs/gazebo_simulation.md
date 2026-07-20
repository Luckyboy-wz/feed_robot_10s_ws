# Gazebo Simulation

This package includes a first-stage Gazebo Classic preview launch. It spawns the current
robot scene into an empty Gazebo world as a static model. This is for checking model
placement, meshes, and scene scale before adding `ros2_control`.

## Install Gazebo ROS Packages

On ROS 2 Humble, install Gazebo Classic integration if it is not already available:

```bash
sudo apt update
sudo apt install ros-humble-gazebo-ros-pkgs
```

For trajectory execution inside Gazebo, also install the ROS 2 control integration:

```bash
sudo apt install ros-humble-gazebo-ros2-control ros-humble-ros2-controllers
```

Check the installation:

```bash
source /opt/ros/humble/setup.bash
ros2 pkg prefix gazebo_ros
command -v gazebo
```

## Build

```bash
cd ~/feed_robot_ws
source /opt/ros/humble/setup.bash
colcon build --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

## Launch Static Preview

```bash
ros2 launch feed_robot_scara_description gazebo.launch.py
```

The launch file:

- starts `robot_state_publisher`
- starts Gazebo Classic with `worlds/feed_robot_empty.world`
- spawns `feed_robot_scene.urdf.xacro` through `gazebo_ros/spawn_entity.py`
- passes `gazebo_static:=true` so the model is fixed for first-load inspection

## Troubleshooting Empty Gazebo Window

If Gazebo opens but the robot scene is empty, close Gazebo and stop any old server/client
processes:

```bash
pkill -f gzserver || true
pkill -f gzclient || true
pkill -f gazebo || true
```

Then rebuild and launch again:

```bash
cd ~/feed_robot_ws
source /opt/ros/humble/setup.bash
colcon build --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
ros2 launch feed_robot_scara_description gazebo.launch.py
```

The launch log should include:

```text
Spawn status: SpawnEntity: Successfully spawned entity [feed_robot_scene]
```

This launch explicitly loads `libgazebo_ros_factory.so` and runs `spawn_entity.py` with
`/usr/bin/python3` so it does not accidentally use an Anaconda Python environment.

If the log says the entity spawned successfully but the scene still looks empty, the model
may have been converted to an empty SDF because the URDF links are missing inertial data.
The description package now provides lightweight inertial blocks for Gazebo preview links.
You can confirm the converted SDF contains visuals with:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
xacro src/feed_robot_scara_description/urdf/feed_robot_scene.urdf.xacro \
  gazebo_static:=true root_link:=gazebo_world > /tmp/feed_robot_gazebo.urdf
gz sdf -p /tmp/feed_robot_gazebo.urdf | grep "<visual"
```

## Launch Controllable Simulation

Use this launch after `gazebo_ros2_control`, `controller_manager`, and
`joint_trajectory_controller` are installed:

```bash
cd ~/feed_robot_ws
source /opt/ros/humble/setup.bash
colcon build --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
ros2 launch feed_robot_scara_description gazebo_control.launch.py
```

To launch Gazebo and RViz together for synchronized inspection:

```bash
ros2 launch feed_robot_scara_description gazebo_rviz_control.launch.py
```

This RViz view uses `gazebo_world` as the fixed frame so it matches the Gazebo control
robot description.

To launch Gazebo/RViz and automatically play the saved full trajectory:

```bash
ros2 launch feed_robot_scara_description gazebo_rviz_play_trajectory.launch.py
```

To automatically play only one segment:

```bash
ros2 launch feed_robot_scara_description gazebo_rviz_play_trajectory.launch.py segments:=6
```

To launch the same Gazebo/RViz view but skip automatic playback:

```bash
ros2 launch feed_robot_scara_description gazebo_rviz_play_trajectory.launch.py auto_play:=false
```

Useful launch arguments:

```text
segments:=6          Play one segment, or use 3-7 for a range. Empty plays all segments.
play_delay:=22.0     Seconds to wait before starting playback.
speed_scale:=1.0     Playback speed scale.
auto_play:=true      Start trajectory playback automatically.
```

Check that the controllers loaded:

```bash
ros2 control list_controllers
```

Expected controllers:

```text
joint_state_broadcaster
all_feed_arms_with_base_controller
```

The Gazebo trajectory controller exposes:

```text
/all_feed_arms_with_base_controller/joint_trajectory
/all_feed_arms_with_base_controller/follow_joint_trajectory
```

To play the saved feeding trajectory into Gazebo through the topic interface:

```bash
ros2 run feed_robot_scara_description execute_saved_trajectory.py \
  --mode topic \
  --trajectory output/left_cage_sequence_trajectory.yaml \
  --trajectory-topic /all_feed_arms_with_base_controller/joint_trajectory \
  --zero-header-stamp
```

To use the action interface:

```bash
ros2 run feed_robot_scara_description execute_saved_trajectory.py \
  --mode action \
  --trajectory output/left_cage_sequence_trajectory.yaml \
  --action-name /all_feed_arms_with_base_controller/follow_joint_trajectory \
  --zero-header-stamp
```

To inspect only one trajectory segment while Gazebo and RViz are open:

```bash
ros2 run feed_robot_scara_description execute_saved_trajectory.py \
  --mode action \
  --segments 6 \
  --action-name /all_feed_arms_with_base_controller/follow_joint_trajectory \
  --zero-header-stamp \
  --prepend-current-state
```

## Current Limitation

The controllable simulation is a position-command simulation layer. It is intended for
software trajectory validation, not accurate motor dynamics. The inertial values are
lightweight preview values and should be replaced with measured values before physics
validation.
