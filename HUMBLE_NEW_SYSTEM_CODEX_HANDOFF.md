# Feed Robot Humble New-System Handoff

## Purpose

Use this document when continuing this repository on a clean Ubuntu 22.04
system with ROS 2 Humble. This is an existing project: clone it and continue
from the source tree. Do not install ROS 2 Foxy, copy old Foxy workspaces, or
recreate the robot from unrelated generated files.

## Initial Prompt for Codex

Give the following instructions to Codex after cloning the repository:

```text
This is a clean Ubuntu 22.04 + ROS 2 Humble system. Continue the feed robot
project in the current repository.

First inspect this handoff document, the repository layout, any AGENTS.md
instructions, `git status`, and the installed Humble dependencies. Then give
an implementation plan before changing code.

The project includes robot STL assets, Xacro/URDF, RViz, Gazebo Classic,
MoveIt, a saved feeding trajectory, RS485 actuator support, and RS04 CAN motor
support. Preserve those capabilities and make changes minimally.

Current hardware priority: upper_arm_1 uses three RS04 CAN motors in CSP mode.
Joint 2 still needs the smoothest possible acceleration and deceleration;
prioritize trajectory acceleration/jerk shaping and telemetry before making
large gain changes. Homing must select the nearest direction to each saved
zero and keep every motor enabled and holding at the final zero.

Never reset a motor zero point. Never run two processes that access
/dev/ttyUSB0. Do not commit, push, reset, delete, or overwrite Git history
unless I explicitly request it.
```

## Repository Layout

```text
src/feed_robot_scara_description/
  meshes/                         SolidWorks STL exports
  urdf/                           Robot Xacro/URDF model
  launch/                         RViz, Gazebo, and hardware launches
  config/                         ros2_control and hardware configuration
  worlds/                         Gazebo Classic world
  rviz/                           RViz configurations
  scripts/                        Trajectory, RS485, and RS04 tools
  docs/hardware_protocol_notes.md RS04 and RS485 protocol reference
src/feed_robot_scara_moveit_config/
  config/                         SRDF, limits, kinematics, controllers
  launch/                         MoveIt launches
output/left_cage_sequence_trajectory.yaml
                                 Saved nine-segment feeding sequence
```

Important scripts:

```text
execute_saved_trajectory.py              Trajectory interpolation/execution
rs04_usbcan_serial_driver.py              RS04 USB-CAN bus driver and telemetry
home_upper_arm1_can_zero.py               Three-axis nearest-direction homing
tune_upper_arm1_feed_csp_gains.py        CSP gain and trajectory test tool
plot_rs04_motion_curves.py                Telemetry plotting
plan_left_cage_sequence.py                MoveIt feeding-sequence planner
```

## Humble Environment and Build

Use the system Python and source Humble before this workspace:

```bash
cd ~/feed_robot_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Do not source a Foxy setup file in the same shell. Keep `build/`, `install/`,
`log/`, Python caches, and generated telemetry out of Git.

## Robot Model Reference

- Root frame: `world`; all dimensions are metres and radians.
- STL files exported in millimetres use mesh scale `0.001 0.001 0.001`.
- Base linear joint moves along `+X`, range `[-0.6, 10.5]` m.
- Upper arm 1 mount: `(0.145, 0.293, 1.406)`.
- Upper arm 2 mount: `(-0.145, 0.293, 1.406)`.
- Lower arm mount: `(0, 0.325, 1.019)`.
- Upper SCARA link lengths: `l1 = 0.344` m and `l2 = 0.344` m.
- All rotary joint axes are `+Z`.

Authoritative folded hardware/planning home state:

```text
base = 0
upper_arm_1: z=0, joint1=-1.5708, joint2=3.1416, wrist=-1.5708
upper_arm_2: z=0, joint1= 1.5708, joint2=-3.1416, wrist= 1.5708
lower_arm:   z=0, joint1=-1.5708, joint2=3.1416, wrist=-1.5708
```

The source Xacro files are authoritative for every mesh visual offset, joint
origin, limit, cage pose, collision box, and feed-target coordinate. Inspect
them before changing geometry rather than duplicating values in new code.

## Simulation and Motion Planning

- RViz fixed frame is `world`.
- Gazebo uses Gazebo Classic with `gazebo_ros2_control` and a 100 Hz controller
  manager.
- The main trajectory controller is
  `all_feed_arms_with_base_controller` for 13 joints.
- MoveIt groups include `upper_arm_1`, `upper_arm_1_with_base`,
  `upper_arm_2`, `lower_arm`, `all_feed_arms`, and
  `all_feed_arms_with_base`.
- The saved trajectory has nine segments: raise, station-1 retract/feed/retract,
  move base to station 2, station-2 retract/feed/retract, lower, return home.

Never command only the three upper-arm CAN joints through all nine segments
unless base and Z axes are independently synchronized; segment 5 moves the
base and later segments can otherwise be unsafe.

## RS04 Hardware Rules

Upper arm 1 CAN IDs and modes:

```text
CAN ID 1: upper_arm_1_joint1, CSP
CAN ID 2: upper_arm_1_joint2, CSP
CAN ID 3: upper_arm_1_end_effector_joint, CSP
```

Run exactly one driver process for `/dev/ttyUSB0`:

```bash
cd ~/feed_robot_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run feed_robot_scara_description rs04_usbcan_serial_driver.py \
  --port /dev/ttyUSB0 --enable-bus
```

For joint-2 telemetry, add:

```bash
--telemetry-can-id 2 --telemetry-rate 10 \
--telemetry-output output/joint2_csp_motion.csv \
--telemetry-position-scale -1.0 --telemetry-position-offset 3.1416
```

Current useful motion-test settings for CAN ID 2:

```text
spd_kp = 1
spd_ki = 0.005
loc_kp = 30
speed_scale = 0.8
```

After the test, restore only joint-2 holding gains from the motor controller
record: `spd_kp=6`, `spd_ki=0.02`, `loc_kp=60`. Do not modify current-loop
gains unless explicitly directed by the motor vendor.

The parameter indices are `loc_kp=0x701E`, `spd_kp=0x701F`, and
`spd_ki=0x7020`.

## Current Diagnosis and Safe Test Order

Joint 2 shakes mainly during acceleration and deceleration, while mid-motion is
relatively stable. This points more strongly to trajectory excitation,
acceleration/jerk, static friction, gravity load, backlash, cable drag, or USB
timing than to position/velocity gains alone.

1. Use `--joint2-only` to isolate the joint.
2. Compare `speed_scale` values `0.8`, `0.6`, and `0.5`.
3. Record joint-2 telemetry and plot position, velocity, and acceleration.
4. Improve soft start/stop or jerk-limited trajectory behavior before making
   major gain changes.
5. If slowing down does not help, inspect mechanics, load centre of gravity,
   backlash, static friction, cable routing, and USB-CAN timing.

VirtualBox can make USB-CAN feedback and timing unreliable. Perform final
hardware validation on native Ubuntu 22.04.

## Git Policy

The repository is private. Do not commit or push any change without direct
user approval. Before a requested commit, review `git status`, exclude build
products and telemetry, and verify no credentials or machine-specific files
are included.
