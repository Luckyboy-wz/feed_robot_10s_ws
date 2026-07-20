# Feed Robot Workspace

ROS 2 Humble workspace for a rabbitry feeding robot.  It contains the Gazebo/RViz/MoveIt model, collision geometry, saved demonstration trajectories, and a gated real-hardware backend for **upper arm 1 plus its Z axis**.

## Current scope

- Gazebo/MoveIt model: base linear axis, three SCARA arms, three vertical axes, and rabbit-cage collision geometry.
- Saved two-station demonstration: `output/left_cage_sequence_trajectory.yaml`, segments 1–9.
- Real bench scope: only upper-arm-1 CAN IDs 1–3 and `upper_arm_1_z_joint` over RS485.
- The real backend is a controlled single-station test path, not a 13-axis production controller.  Never send the complete simulated trajectory to the real bench.

Read [the project handover](src/feed_robot_scara_description/docs/project_handover_2026-07-19.md) for geometry, wiring history, limitations, and the 18-cage-per-side roadmap.

## Build

```bash
source /opt/ros/humble/setup.bash
cd ~/feed_robot_ws
colcon build --symlink-install
source install/setup.bash
```

## Full Gazebo simulation

This is simulation only and plays all nine saved phases, including station 2.

```bash
source /opt/ros/humble/setup.bash
source ~/feed_robot_ws/install/setup.bash
cd ~/feed_robot_ws

ros2 launch feed_robot_scara_description gazebo_rviz_play_trajectory.launch.py \
  trajectory:=/home/$USER/feed_robot_ws/output/left_cage_sequence_trajectory.yaml \
  segments:=1-9 \
  speed_scale:=1.0
```

## Real upper-arm-1 backend

The supported real path is `single_station_hardware.launch.py` plus
`upper_arm1_hardware_bridge.py`.  It is deliberately separate from Gazebo and from the old saved-trajectory player.

Do not treat a Gazebo, RViz, Mock, or plan-only result as real-hardware acceptance.  Before any real movement, an operator must manually confirm that the three CAN joints are parked in the previously verified safe region, the expected route to host home is clear, the Z axis can search toward its ORG switch, and the emergency stop is immediately usable.

The bridge has three stages:

1. **No I/O** — safe default; opens no serial port and cannot move.
2. **Read-only health** — opens the two configured ports only to read feedback/fault state; cannot home or move.
3. **Explicit execution** — requires the execution YAML, launch flags, a successful explicit home, a runtime motion gate, and a one-task confirmation.

### 1. No-I/O startup or Mock check

The default command opens no CAN or RS485 port:

```bash
ros2 launch feed_robot_scara_description single_station_hardware.launch.py
```

For an in-memory ROS-flow check, use Mock mode.  It never accesses the adapters or motors:

```bash
ros2 launch feed_robot_scara_description single_station_hardware.launch.py \
  config:=config/single_station_hardware_execute.yaml \
  mock:=true
```

### 2. Real read-only health check

After power, wiring, clearance, and physical emergency-stop checks, start the plan-only profile with real read-only I/O:

```bash
ros2 launch feed_robot_scara_description single_station_hardware.launch.py \
  config:=config/single_station_hardware.yaml \
  real_io:=true
```

In another terminal, request a fresh status snapshot:

```bash
ros2 service call /feed_robot/upper_arm1/health_check std_srvs/srv/Trigger "{}"
```

The returned status must show both buses online, fresh joint feedback, known CAN fault status, and no fault.  This mode cannot issue home or motion commands.

### 3. Explicit real home and one station task

Only after the operator has re-confirmed the safe parked pose and homing directions, start the execution profile.  Startup itself still does not move:

```bash
ros2 launch feed_robot_scara_description single_station_hardware.launch.py \
  config:=config/single_station_hardware_execute.yaml \
  real_io:=true \
  real_motion:=true \
  operator_confirmed:=true \
  parked_joints_confirmed:=true
```

Then perform the following sequence, stopping immediately if any status, direction, sound, or clearance is unexpected.

```bash
# This is real motion: Z searches for its ORG input, then CAN joints move to host home.
ros2 service call /feed_robot/upper_arm1/home std_srvs/srv/Trigger "{}"

# Only after home reports success.
ros2 service call /feed_robot/upper_arm1/set_motion_enabled std_srvs/srv/SetBool "{data: true}"

# Publishes one stamped nominal target, confirms one task, and starts it.
ros2 run feed_robot_scara_description submit_single_station_target.py \
  --config config/single_station_hardware_execute.yaml \
  --use-nominal \
  --confirm-and-start
```

The task manager plans the current target with MoveIt, executes Z endpoints through RS485 PR, streams the three planar joints through CAN CSP, verifies each phase, retracts, lowers, and disarms its software motion gate after the terminal state.  The nominal target and physical outlet height must be accepted for the installed machine before this command is used.

For a software stop, request the bridge stop service; use the physical emergency stop first for an immediate hazard:

```bash
ros2 service call /feed_robot/upper_arm1/stop std_srvs/srv/Trigger "{}"
```

The software stop is not a replacement for the physical emergency stop or a verified mechanical brake function.

### Legacy direct tools are not the real workflow

`play_upper_arm1_smooth_hardware.py`, `upper_arm1_can_trajectory_executor.py`,
`rs04_usbcan_serial_driver.py`, `rs485_modbus_driver.py`, and the direct homing tools are legacy/diagnostic paths.  Do not use them for this backend and never run any of them while the bridge owns CAN or RS485.  Likewise, use `/feed_robot/upper_arm1/health_check` instead of opening a second direct status tool while the bridge is running.

## Production roadmap

The real rabbitry has 18 cages per row and feeds both sides.  Do not copy the two-station demonstration 36 times.  The next architecture should use a data-driven cage layout and a recoverable task/state machine that records each cage result.
