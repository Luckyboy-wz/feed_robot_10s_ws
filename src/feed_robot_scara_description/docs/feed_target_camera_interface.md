# Feed Target Camera Interface

This package expects the vision module to publish detected feed-box center points before
planning the feeding sequence.

## Topic

- Topic: `/feed_target_centers`
- Type: `geometry_msgs/msg/PoseArray`
- Frame: `world`
- Unit: meters
- Meaning: each pose position is the center point of one feed box.

Orientation is currently ignored. Set `orientation.w = 1.0` if no orientation is provided.

## Pose Order

The `PoseArray.poses` list must contain six poses in this exact order:

1. `left_upper_box_01_target`
2. `left_upper_box_02_target`
3. `left_upper_box_03_target`
4. `left_upper_box_04_target`
5. `left_lower_box_01_target`
6. `left_lower_box_02_target`

The planner adds the discharge clearance itself. The camera should publish the feed-box
center positions, not the final discharge outlet positions.

## Current Nominal Points

These are the current nominal points used by the virtual camera:

| Target | x | y | z |
| --- | ---: | ---: | ---: |
| `left_upper_box_01_target` | -0.350 | 1.026 | 1.39995 |
| `left_upper_box_02_target` | 0.350 | 1.026 | 1.39995 |
| `left_upper_box_03_target` | 0.550 | 1.026 | 1.39995 |
| `left_upper_box_04_target` | 1.250 | 1.026 | 1.39995 |
| `left_lower_box_01_target` | -0.09713 | 1.02724 | 0.950 |
| `left_lower_box_02_target` | 0.80287 | 1.02724 | 0.950 |

## Validation

Before using real camera data, run:

```bash
ros2 run feed_robot_scara_description validate_feed_target_centers.py --once
```

The validator checks:

- exactly six poses are available
- `header.frame_id` is `world`
- message timestamp is recent
- all coordinates are inside the configured left-cage bounds
- upper and lower points are separated by height
- points are ordered from left to right by X within each layer

## Planner Usage

Use topic data explicitly:

```bash
ros2 run feed_robot_scara_description plan_left_cage_sequence.py --target-source topic --return-home --save-trajectory
```

During early debugging, `--target-source auto` falls back to the URDF target frames if
no camera message is received.

## Launch Modes

Virtual-camera debugging mode:

```bash
ros2 launch feed_robot_scara_description feed_left_cage_camera_demo.launch.py run_planner:=true
```

Real-camera mode:

```bash
ros2 launch feed_robot_scara_description feed_left_cage_camera_demo.launch.py \
  use_virtual_camera:=false \
  target_source:=topic \
  camera_wait_timeout:=10.0 \
  run_planner:=true
```

In real-camera mode, start the vision package separately before or immediately after this
launch file. If no valid `/feed_target_centers` message is received before
`camera_wait_timeout`, validation/planning will fail instead of falling back to fixed URDF
targets.
