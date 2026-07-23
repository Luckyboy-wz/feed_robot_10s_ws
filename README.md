# Feed Robot Plus Workspace

This is a ROS 2 Humble workspace for a rabbitry feeding robot. It contains the robot model, Gazebo/RViz/MoveIt simulation, saved demonstration trajectories, and a **real-hardware, safety-gated workflow for upper arm 1 and its Z axis**.

The project is intentionally split into two scopes:

1. **Whole-scene simulation** — the model includes the base axis, three SCARA arms, Z axes, rabbit cages, collision geometry, RViz, Gazebo, and saved two-station demonstration trajectories.
2. **Validated real hardware scope** — one arm only: `upper_arm_1_joint1`, `upper_arm_1_joint2`, `upper_arm_1_end_effector_joint` over USB-CAN, plus `upper_arm_1_z_joint` over RS485.

> Safety boundary: simulation success is not real-hardware acceptance. The only supported real workflow is the single-station workflow documented below. Do not send a saved full-scene trajectory or legacy direct-player command to the installed machine.

## What works now

The following real sequence has been exercised on the current upper-arm-1 bench:

```text
safe preflight
  -> Z ORG home + CAN host home
  -> raise Z
  -> approach the nominal feed pose
  -> hold for 2 seconds
  -> retract
  -> lower Z
  -> disarm the software motion gate
```

Each motion phase reads real feedback and checks the endpoint error before the next phase starts. The hold represents the feeding window; **a separate physical dispensing actuator is not controlled by this repository yet**.

## System overview

```text
Runtime target / nominal target
        |
        v
station_task_manager.py ---- MoveIt / move_group ---- collision-aware trajectory
        |                              |
        | FollowJointTrajectory        |
        v                              v
upper_arm1_hardware_bridge.py ---- /joint_states ---- robot_state_publisher -> RViz
        |
        +-- USB-CAN / RS04 CSP -> CAN IDs 1, 2, 3
        |
        +-- RS485 / CL2C PR  -> upper_arm_1_z_joint
```

The task manager is the coordinator. It plans and verifies one stage at a time. The hardware bridge is the only process allowed to own the CAN and RS485 ports during the supported real workflow.

## Repository layout

| Path | Purpose |
| --- | --- |
| `src/feed_robot_scara_description/urdf/` | Xacro robot, cage, joint, visual, and collision definitions. |
| `src/feed_robot_scara_description/meshes/` | Visual and simplified STL meshes. |
| `src/feed_robot_scara_description/launch/` | Gazebo, RViz, simulation, and real-hardware launch files. |
| `src/feed_robot_scara_description/config/` | Hardware mapping, single-station profiles, and Gazebo controller configuration. |
| `src/feed_robot_scara_description/scripts/` | ROS nodes, command-line tools, legacy players, diagnostics, and tuning tools. |
| `src/feed_robot_scara_description/hardware/` | CAN/RS485 safety abstractions and trajectory sampling helpers. |
| `src/feed_robot_scara_description/test/` | Offline automated tests; they do not open real serial ports. |
| `src/feed_robot_scara_moveit_config/` | MoveIt SRDF, planners, joint limits, controllers, and MoveIt launch files. |
| `output/*.yaml` | Saved simulation/demo trajectories. Other runtime telemetry is intentionally ignored by Git. |
| `README_CN.md` | Chinese version of this guide. |

## Prerequisites and build

The workspace targets Ubuntu with ROS 2 Humble. Install ROS 2 Humble, MoveIt 2, Gazebo dependencies, Python 3, and `pyserial` before using hardware tools.

```bash
source /opt/ros/humble/setup.bash
cd ~/feed_robot_plus_ws
colcon build --symlink-install
source install/setup.bash
```

Run the offline Python tests after code changes:

```bash
python3 -m pytest -q \
  src/feed_robot_scara_description/test/test_task_manager_safety.py \
  src/feed_robot_scara_description/test/test_upper_arm1_hardware_backend.py \
  src/feed_robot_scara_description/test/test_station_planner.py \
  src/feed_robot_scara_description/test/test_target_validator.py
```

## Main ROS nodes

### `robot_state_publisher`

Provided by ROS. It reads the Xacro-generated `robot_description` and turns joint positions from `/joint_states` into TF transforms. RViz and MoveIt use those transforms to display the robot in the correct pose.

### `move_group`

Provided by MoveIt. It receives planning requests from the station task manager and returns collision-aware trajectories for the `upper_arm_1` planning group. It plans only; it does **not** open CAN or RS485 or directly command the motors in this project.

### `upper_arm1_hardware_bridge.py`

The real-hardware bridge. It owns the USB-CAN and RS485 ports, reads feedback, publishes real joint states, performs Z/CAN homing, and is the Action server that sends motion to the drivers.

Important behavior:

- Starts with motion disabled.
- Opens no physical port unless launched with `real_io:=true`.
- Requires explicit home, a temporary motion gate, and a confirmed task before accepting real motion.
- Uses RS04 CSP for the three planar joints and CL2C PR motion for Z.
- Holds continuous raw-angle references so ID3 does not jump between equivalent `0` and `2*pi` references.

### `station_task_manager.py`

The single-station state machine. It receives one runtime target, asks MoveIt to plan four stages, sends each trajectory to the bridge, verifies feedback, writes a JSON result, and disarms motion after a terminal state.

Its normal stages are:

```text
HARDWARE_CHECK
-> HOME_OR_READY_CHECK
-> VALIDATE_TARGET
-> Z_RAISE
-> APPROACH
-> FEED_HOLD
-> RETRACT
-> Z_LOWER
-> DONE
```

### RViz and Gazebo

- **RViz** is a visual supervisor. It shows the robot model, planned pose, and current `/joint_states`; it does not control the motors.
- **Gazebo** is a simulation environment. It is useful for geometry, collision, and trajectory checks, but it is separate from the real hardware bridge.

### Target helper nodes/tools

- `submit_single_station_target.py` is the normal command-line client for a real single station. It publishes a target request, confirms one task, and starts it. It never talks to motors directly.
- `virtual_single_station_target.py` and `virtual_feed_target_camera.py` are development/test target publishers.
- `plan_to_feed_target.py` and `validate_feed_target_centers.py` are planning/geometry helpers.

## ROS interfaces

Names below are from `config/single_station_hardware_execute.yaml`, the real execution profile.

### Topics

| Name | Type | Publisher -> subscriber | Purpose |
| --- | --- | --- | --- |
| `/joint_states` | `sensor_msgs/msg/JointState` | hardware bridge -> robot state publisher, MoveIt, manager, RViz | Current measured upper-arm-1 state plus declared parked state for unmeasured axes. |
| `/feed_robot/upper_arm1/hardware_status` | `std_msgs/msg/String` (JSON) | hardware bridge -> task manager | Bus health, faults, home state, motion-gate state, and last feedback. |
| `/feed_robot/single_station/target_request` | `std_msgs/msg/String` (JSON) | target CLI -> task manager | Atomic hardware target request, including pose and request ID. This is the preferred real-hardware input. |
| `/feed_robot/single_station/target` | `geometry_msgs/msg/PoseStamped` | optional legacy/visual client -> manager | Pose target. Disabled as a legacy input in the hardware profile. |
| `/feed_robot/single_station/target_valid` | `std_msgs/msg/Bool` | optional legacy client -> manager | Validity flag for the legacy target path. |
| `/feed_robot/single_station/cancel` | `std_msgs/msg/Bool` | operator/client -> manager | Requests task cancellation; the manager then asks the bridge to stop. |
| `/feed_robot/single_station/status` | `std_msgs/msg/String` (JSON) | manager -> observers | Current state-machine stage and progress. |
| `/feed_robot/single_station/result` | `std_msgs/msg/String` (JSON, transient local) | manager -> observers | Final result: success/failure, timing, endpoint state, and result-file path. |

### Action

| Name | Type | Client -> server | Purpose |
| --- | --- | --- | --- |
| `/upper_arm1_hardware_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | task manager -> hardware bridge | Executes either exactly the three CAN planar joints or exactly the Z joint. The bridge rejects mixed/unknown joint sets. |

The Action is primarily an internal interface. Operators should start a task through `submit_single_station_target.py`, not manually compose raw trajectories.

### Hardware-bridge services

| Service | Type | What it does |
| --- | --- | --- |
| `/feed_robot/upper_arm1/health_check` | `std_srvs/srv/Trigger` | Read-only snapshot of CAN, RS485, feedback freshness, faults, and session readiness. |
| `/feed_robot/upper_arm1/safe_stop_preflight` | `std_srvs/srv/Trigger` | Sends RS04 Type-4 stop frames and reads Type-2 fault feedback. It may release holding torque; use only after confirming the mechanism is supported and clear. |
| `/feed_robot/upper_arm1/home` | `std_srvs/srv/Trigger` | Real motion: homes Z against the configured ORG input, then moves CAN joints to verified host-home positions. Motion remains disarmed after success. |
| `/feed_robot/upper_arm1/set_motion_enabled` | `std_srvs/srv/SetBool` | Opens or closes the short-lived software motion gate. `true` does not itself move the robot; a confirmed task must still start within the gate timeout. |
| `/feed_robot/upper_arm1/stop` | `std_srvs/srv/Trigger` | Cancels software motion and requests the documented safe stop. It is not a replacement for the physical emergency stop. |

### Task-manager services

| Service | Type | What it does |
| --- | --- | --- |
| `/feed_robot/single_station/target_ready` | `std_srvs/srv/Trigger` | Confirms that a fresh, valid target has reached the manager. |
| `/feed_robot/single_station/confirm_next_task` | `std_srvs/srv/Trigger` | Approves exactly one hardware task for a short confirmation window. Requires healthy, homed hardware and an open motion gate. |
| `/feed_robot/single_station/start` | `std_srvs/srv/Trigger` | Starts the already-confirmed task. |

## Real hardware workflow

### Before every real task

1. Confirm physical clearance, cabling, parked pose, and the physical emergency stop.
2. Confirm only upper arm 1 and its Z axis are in scope.
3. Do not run legacy direct CAN/RS485 tools while the bridge is running; the bridge owns both ports.
4. Start the execution launch. Starting it does not move the robot.

Terminal 1:

```bash
cd ~/feed_robot_plus_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch feed_robot_scara_description single_station_hardware.launch.py \
  config:=config/single_station_hardware_execute.yaml \
  real_io:=true \
  real_motion:=true \
  operator_confirmed:=true \
  parked_joints_confirmed:=true \
  safe_stop_preflight:=true
```

Terminal 2, after the launch is ready:

```bash
cd ~/feed_robot_plus_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

# Read faults using an explicit Type-4 stop preflight.
ros2 service call /feed_robot/upper_arm1/safe_stop_preflight \
  std_srvs/srv/Trigger "{}"

# Real motion: Z ORG home, then CAN host home.
ros2 service call /feed_robot/upper_arm1/home \
  std_srvs/srv/Trigger "{}"

# Arm one task for at most 60 seconds.
ros2 service call /feed_robot/upper_arm1/set_motion_enabled \
  std_srvs/srv/SetBool "{data: true}"

# Publish the nominal target, confirm one task, and start it.
ros2 run feed_robot_scara_description submit_single_station_target.py \
  --config config/single_station_hardware_execute.yaml \
  --use-nominal \
  --confirm-and-start
```

The final command causes the real task to start. After completion or failure, the manager closes the software motion gate. For an immediate hazard, use the physical emergency stop first. For a normal software stop:

```bash
ros2 service call /feed_robot/upper_arm1/stop std_srvs/srv/Trigger "{}"
```

### Read-only hardware check

To open the ports only for feedback, without home or motion authorization:

```bash
ros2 launch feed_robot_scara_description single_station_hardware.launch.py \
  config:=config/single_station_hardware.yaml \
  real_io:=true
```

Then call `/feed_robot/upper_arm1/health_check` from another terminal.

## Gazebo and RViz

Run the saved two-station simulation (segments 1–9):

```bash
cd ~/feed_robot_plus_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch feed_robot_scara_description gazebo_rviz_play_trajectory.launch.py \
  trajectory:=$PWD/output/left_cage_sequence_trajectory.yaml \
  segments:=1-9 \
  speed_scale:=1.0
```

Other useful launch files:

| Launch file | Use |
| --- | --- |
| `display.launch.py` | Display the robot model in RViz. |
| `gazebo.launch.py` | Start the Gazebo scene. |
| `gazebo_control.launch.py` | Start Gazebo with ROS 2 controllers. |
| `gazebo_rviz_control.launch.py` | Gazebo controller simulation plus RViz. |
| `single_station_online.launch.py` | Online single-station simulation path. |
| `single_station_hardware.launch.py` | Real-hardware-capable launch; defaults to safe no-I/O mode. |

## Legacy and diagnostic tools

These tools remain in the repository for diagnostics, data collection, or historical trajectory playback. They are **not** the supported production hardware path:

- `play_upper_arm1_smooth_hardware.py`
- `execute_saved_trajectory.py`
- `upper_arm1_can_trajectory_executor.py`
- `rs04_usbcan_serial_driver.py`
- `rs485_modbus_driver.py`
- `home_upper_arm1_can_zero.py`
- `home_upper_arm1_z_rs485.py`
- gain-tuning and telemetry scripts

Never run one of these while `upper_arm1_hardware_bridge.py` owns CAN or RS485. Use the bridge health service instead of opening a second serial client.

## Current limitations and next steps

- Only upper arm 1 plus its Z axis is validated on real hardware.
- The feeding hold is timed; there is no integrated command for a physical dispensing actuator.
- The complete 18-cage-per-side rabbitry needs a data-driven cage layout and a recoverable multi-station scheduler, not copied fixed trajectories.
- Every new target, cage geometry, payload, motor gain, or mechanical change requires simulation and supervised hardware re-validation.

For detailed geometry, wiring history, and planning notes, read:

- `HUMBLE_NEW_SYSTEM_CODEX_HANDOFF.md`
- `src/feed_robot_scara_description/docs/project_handover_2026-07-19.md`
- `src/feed_robot_scara_description/docs/real_hardware_test_checklist.md`
- `src/feed_robot_scara_description/docs/upper_arm1_hardware_backend.md`
