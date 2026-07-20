# Saved Trajectory Execution

`plan_left_cage_sequence.py` saves the planned feeding motion to:

```bash
output/left_cage_sequence_trajectory.yaml
```

`execute_saved_trajectory.py` reads this YAML and sends it through one of three modes.

## Preview Mode

Publishes sampled joint positions to `/joint_states`.

```bash
ros2 run feed_robot_scara_description execute_saved_trajectory.py \
  --mode joint_states \
  --trajectory output/left_cage_sequence_trajectory.yaml
```

## Topic Mode

Publishes each segment as `trajectory_msgs/msg/JointTrajectory`.

```bash
ros2 run feed_robot_scara_description execute_saved_trajectory.py \
  --mode topic \
  --trajectory-topic /all_feed_arms_with_base_controller/joint_trajectory
```

## Action Mode

Sends each segment to a standard `control_msgs/action/FollowJointTrajectory` server.

```bash
ros2 run feed_robot_scara_description execute_saved_trajectory.py \
  --mode action \
  --action-name /all_feed_arms_with_base_controller/follow_joint_trajectory
```

## Useful Checks

Print the trajectory summary without moving anything:

```bash
ros2 run feed_robot_scara_description execute_saved_trajectory.py --dry-run
```

Print only selected segment summaries:

```bash
ros2 run feed_robot_scara_description execute_saved_trajectory.py \
  --dry-run \
  --segments 3,6
```

Run only one segment:

```bash
ros2 run feed_robot_scara_description execute_saved_trajectory.py \
  --mode action \
  --segments 6 \
  --zero-header-stamp \
  --prepend-current-state
```

Run a segment range:

```bash
ros2 run feed_robot_scara_description execute_saved_trajectory.py \
  --mode action \
  --segments 3-7 \
  --zero-header-stamp \
  --prepend-current-state
```

Run at half speed:

```bash
ros2 run feed_robot_scara_description execute_saved_trajectory.py --speed-scale 0.5
```

Run twice as fast:

```bash
ros2 run feed_robot_scara_description execute_saved_trajectory.py --speed-scale 2.0
```

Before using hardware, confirm whether the hardware controller accepts:

- `FollowJointTrajectory` action, preferred
- `JointTrajectory` topic
- another custom command interface

If it uses a custom interface, keep this node as the YAML reader and replace only the final
send method.

## Hardware Split Mode

For the current hardware layout, linear modules are split to RS485 and revolute joints are
split to CAN according to:

```bash
src/feed_robot_scara_description/config/hardware_interface.yaml
```

Run:

```bash
ros2 run feed_robot_scara_description execute_saved_trajectory.py \
  --mode hardware \
  --trajectory output/left_cage_sequence_trajectory.yaml
```

Default output topics:

- `/feed_robot/hardware/rs485_commands`
- `/feed_robot/hardware/can_commands`

Both topics currently publish `std_msgs/msg/String` JSON payloads. This is an adapter
boundary: the real RS485 and CAN driver nodes can subscribe to these topics and translate
each command to the exact bus frame required by the motor drivers.

Example payload:

```json
{
  "segment_index": 1,
  "segment_name": "Raise all Z axes to feed heights",
  "point_index": 0,
  "commands": [
    {
      "joint": "upper_arm_1_z_joint",
      "device_id": "upper_arm_1_z",
      "position": 0.0936,
      "unit": "m"
    }
  ]
}
```

For the current single-arm hardware bench, filter output to one arm:

```bash
ros2 run feed_robot_scara_description execute_saved_trajectory.py \
  --mode hardware \
  --hardware-joints upper_arm_1_z_joint,upper_arm_1_joint1,upper_arm_1_joint2,upper_arm_1_end_effector_joint \
  --hardware-point-policy last
```

`--hardware-point-policy last` sends only the final point of each segment. Keep this on for
early hardware tests. Full point-by-point streaming can be enabled later with
`--hardware-point-policy all`.

`play_upper_arm1_smooth_hardware.py` is the separate minimal player for the three
upper-arm CAN motors. It opens the CH340 USB-CAN port itself, puts motors 1--3 into
CSP mode, linearly interpolates selected saved segments at a fixed rate, checks the
mechanical direction/range limits, and can read/confirm the host-defined home targets.

It defaults to the acceleration-limited trajectory, 100 Hz streaming, and
`speed_scale=0.5`. Run it without `--enable-bus` first; that is a dry-run:

```bash
ros2 run feed_robot_scara_description play_upper_arm1_smooth_hardware.py \
  --segments 3-4
```

For real output, add `--enable-bus`. Do not start `rs04_usbcan_serial_driver.py` at the
same time because both programs would attempt to own the same serial port.

## ROS Action to Stable CAN Executor

For the ROS/MoveIt route, use `upper_arm1_can_trajectory_executor.py` instead of the
old topic-to-driver chain.  It is a dedicated standard
`control_msgs/action/FollowJointTrajectory` server for IDs 1--3.  ROS supplies one
whole trajectory goal; the server alone owns USB-CAN and performs the same fixed-rate
interpolation as the minimal player.  No ROS callback sends an individual CAN point.

Start the server in dry-run mode first (it does not open the serial port):

```bash
ros2 run feed_robot_scara_description upper_arm1_can_trajectory_executor.py \
  --action-name /upper_arm_1/follow_joint_trajectory
```

In a second terminal, submit station 1 as one action goal.  The joint filter is
important: this dedicated server accepts only the three upper-arm CAN joints.

```bash
ros2 run feed_robot_scara_description execute_saved_trajectory.py \
  --mode action \
  --trajectory output/left_cage_sequence_accel_limited.yaml \
  --segments 3-4 \
  --action-combine-segments \
  --action-name /upper_arm_1/follow_joint_trajectory \
  --action-joints upper_arm_1_joint1,upper_arm_1_joint2,upper_arm_1_end_effector_joint \
  --zero-header-stamp
```

After that dry-run succeeds, real output is enabled only on the server terminal:

```bash
ros2 run feed_robot_scara_description upper_arm1_can_trajectory_executor.py \
  --action-name /upper_arm_1/follow_joint_trajectory \
  --home-before-goal --home-after-goal \
  --enable-bus
```

`--action-combine-segments` is required with `--home-before-goal` and
`--home-after-goal`; otherwise the YAML client sends each segment as a separate goal
and the arm would home between segments.  Do not run either the minimal player or
`rs04_usbcan_serial_driver.py` while this executor owns the serial port.

Current assumptions in `config/hardware_interface.yaml`:

- RS485 protocol: Modbus RTU
- Linear module motor: Leadshine `57CME12X-BZ`
- Linear module driver: `CL2C-RS57`
- Linear module mode: PR absolute position
- CAN motor protocol: vendor-specific private protocol
- Current test arm CAN IDs: big arm `1`, small arm `2`, wrist `3`

Before enabling a real bus, re-check the generated Modbus register writes and CAN extended
frames against the current driver manuals and the wired controller settings.

## Single-Joint Hardware Test

Use `send_single_joint_test_command.py` before running a saved multi-axis trajectory. By
default it only prints the hardware JSON payload and does not publish anything:

```bash
ros2 run feed_robot_scara_description send_single_joint_test_command.py \
  --joint upper_arm_1_z_joint \
  --position 0.001
```

For the current linear scale, this Z-axis example commands:

```text
0.001 m = 1000 pulses
```

To send that one command to the dry-run RS485 driver, use two terminals.

Terminal 1:

```bash
ros2 run feed_robot_scara_description rs485_modbus_driver.py
```

Terminal 2:

```bash
ros2 run feed_robot_scara_description send_single_joint_test_command.py \
  --joint upper_arm_1_z_joint \
  --position 0.001 \
  --publish
```

For one small CAN joint test, start the dry-run CAN driver and command CAN ID 1 through
`upper_arm_1_joint1`:

```bash
ros2 run feed_robot_scara_description rs04_can_driver.py
```

```bash
ros2 run feed_robot_scara_description send_single_joint_test_command.py \
  --joint upper_arm_1_joint1 \
  --position 0.05 \
  --limit-spd 0.5 \
  --publish
```

Only after the dry-run frame, motor direction, limits, emergency stop, zero position, and
driver alarm state are confirmed should a bus driver be started with `--enable-bus`.
Use `docs/real_hardware_test_checklist.md` as the real-motor bring-up checklist.

## RS485 Status Query

Use `query_rs485_status.py` to read the CL2C command position and motor position registers.
By default it only prints the Modbus read request:

```bash
ros2 run feed_robot_scara_description query_rs485_status.py \
  --joint upper_arm_1_z_joint
```

The default request reads:

```text
0x602A command position high
0x602B command position low
0x602C motor position high
0x602D motor position low
```

To query the real RS485 bus:

```bash
ros2 run feed_robot_scara_description query_rs485_status.py \
  --joint upper_arm_1_z_joint \
  --enable-bus
```

The output includes raw counts and the converted source unit. For the current linear scale,
`1000` counts is reported as `0.001 m`.

## Dry-Run Bus Drivers

The bus driver nodes parse the hardware JSON commands and build real bus frames. By default
they only print frames and do not touch hardware.

Terminal 1:

```bash
ros2 run feed_robot_scara_description rs485_modbus_driver.py
```

Terminal 2:

```bash
ros2 run feed_robot_scara_description rs04_can_driver.py
```

Terminal 3:

```bash
ros2 run feed_robot_scara_description execute_saved_trajectory.py \
  --mode hardware \
  --hardware-joints upper_arm_1_z_joint,upper_arm_1_joint1,upper_arm_1_joint2,upper_arm_1_end_effector_joint
```

Only after wiring, limits, emergency stop, and single-axis direction are confirmed, enable
real bus output:

```bash
ros2 run feed_robot_scara_description rs485_modbus_driver.py --enable-bus
ros2 run feed_robot_scara_description rs04_can_driver.py --enable-bus
```

Real RS485 output requires `pyserial`. Real CAN output requires `python-can` and a configured
SocketCAN interface such as `can0`.
