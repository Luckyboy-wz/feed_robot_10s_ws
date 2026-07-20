# Upper-Arm-1 + Z Real-Hardware Checklist

This checklist applies only to the supported bridge backend for upper arm 1 (CAN IDs 1–3) and `upper_arm_1_z_joint` (RS485).  It is not approval to run the complete simulated 13-axis trajectory.

Mock, Gazebo, RViz, planning, and unit-test success are useful software checks, but none proves that the installed mechanism is safe to move.

## Non-negotiable rules

- Keep a person at the physical emergency stop during every first or changed-hardware run.
- Stop before motion if wiring, direction, clearance, limits, zero positions, target height, or drive alarms are not known.
- Before issuing `/home`, manually confirm the three CAN joints are in the previously verified safe parked region, their route to host home is clear, and the Z axis can search toward its ORG switch without collision or cable interference.
- The physical emergency stop is the emergency mechanism.  The software stop service and the CL2C force-enable register are not substitutes for a verified mechanical brake or power-removal circuit.
- Use exactly one process to own the CAN and RS485 adapters.

## Prohibited legacy paths

Do not run these alongside `upper_arm1_hardware_bridge.py`, and do not use them as the normal real execution path:

- `play_upper_arm1_smooth_hardware.py`
- `upper_arm1_can_trajectory_executor.py`
- `rs04_usbcan_serial_driver.py`
- `rs485_modbus_driver.py`
- direct CAN/RS485 homing, trajectory, or status tools while the bridge is running

Use the bridge health service rather than a second direct serial status reader once the bridge owns the ports.

## 1. Software-only preparation

Build the workspace and, if desired, verify the ROS path with Mock.  Mock opens no real port and sends no motor command.

```bash
source /opt/ros/humble/setup.bash
source ~/feed_robot_ws/install/setup.bash
cd ~/feed_robot_ws

ros2 launch feed_robot_scara_description single_station_hardware.launch.py \
  config:=config/single_station_hardware_execute.yaml mock:=true
```

Exit Mock before any real-port test.  A successful Mock task is not a real-hardware acceptance result.

## 2. Before power and before real I/O

- Verify that the emergency stop has the intended physical effect on every installed drive.
- Verify CAN IDs 1, 2, 3 and the Z RS485 slave ID 1 match the installed hardware.
- Verify only the intended USB-CAN and FTDI adapters are connected:
  - CAN: `/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0`
  - Z: `/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_ABBCDTUG-if00-port0`
- Remove hands, tools, loose cable, and unmodelled objects from all possible motion paths.
- Confirm the target/outlet height and the host-home parking posture for the installed machine; the software cannot infer those physical facts.
- Ensure no legacy direct player, driver, test tool, or another bridge is using either adapter.

## 3. Real read-only health check

Power the controllers, keep motion disarmed, then launch the read-only profile:

```bash
ros2 launch feed_robot_scara_description single_station_hardware.launch.py \
  config:=config/single_station_hardware.yaml real_io:=true
```

Request a fresh snapshot in a second terminal:

```bash
ros2 service call /feed_robot/upper_arm1/health_check std_srvs/srv/Trigger "{}"
```

Pass only when the response reports both buses online, fresh joint state, known CAN fault status, and no CAN or RS485 fault.  Do not continue on a short response, unknown fault state, missing feedback, lock error, or alarm.

If the installed RS04 firmware does not answer the read-only fault-code parameter, use the separate `safe_stop_preflight:=true` launch opt-in and `/feed_robot/upper_arm1/safe_stop_preflight` service only after confirming that a type-4 stop may release torque without causing a hazard.  This service sends stop frames; it is not part of normal read-only health checking.

This profile is plan-only: it cannot home or command motion.

## 4. Explicit real home

After the operator has manually rechecked the safe parked configuration, start a fresh execution-mode launch.  Launching it opens ports but does not itself move the robot.

```bash
ros2 launch feed_robot_scara_description single_station_hardware.launch.py \
  config:=config/single_station_hardware_execute.yaml \
  real_io:=true real_motion:=true operator_confirmed:=true \
  parked_joints_confirmed:=true
```

Only then issue the explicit home command:

```bash
ros2 service call /feed_robot/upper_arm1/home std_srvs/srv/Trigger "{}"
```

This is real motion.  It first runs Z ORG homing and verification, then moves CAN IDs 1–3 to the host-defined home pose using the nearest permitted direction.  Abort with the physical emergency stop if actual movement differs from the confirmed expectation.

Continue only after the call succeeds and `hardware_status` reports the session homed and hardware ready.

## 5. One explicitly confirmed station task

Open the software motion gate only after successful home, then use the helper to publish one stamped target, confirm one task, and start it:

```bash
ros2 service call /feed_robot/upper_arm1/set_motion_enabled std_srvs/srv/SetBool "{data: true}"

ros2 run feed_robot_scara_description submit_single_station_target.py \
  --config config/single_station_hardware_execute.yaml \
  --use-nominal --confirm-and-start
```

The helper is a task-level command, not a direct register writer.  The task manager plans with MoveIt, executes the Z PR endpoints and CAN CSP phases, verifies feedback, returns to its retracted/lowered state, and closes the software motion gate at the terminal state.  Do not manually send an Action trajectory to the bridge.

The configured Z endpoint profile is intentionally conservative for the first real backend run: 30 RPM with 1000/1000 ms-per-1000-RPM acceleration/deceleration.  Do not raise it until a controlled unloaded test has been recorded.

## 6. Stop and acceptance criteria

For an immediate physical hazard, use the physical emergency stop first.  For an orderly software stop:

```bash
ros2 service call /feed_robot/upper_arm1/stop std_srvs/srv/Trigger "{}"
```

Before calling the real backend accepted, record and review at least:

- correct observed direction for CAN IDs 1–3 and Z;
- successful Z ORG and CAN host-home behavior after a fresh bridge session;
- no drive fault, communication error, tracking error, unexpected vibration, cable interference, or collision;
- actual outlet clearance and target height; and
- emergency-stop and post-stop holding/release behavior on the installed mechanism.

If any item fails, keep the system disarmed and return to read-only diagnosis.  Do not bypass the bridge with a direct player to continue testing.
