# Hardware Protocol Notes

This is a short extraction from the provided manuals for the hardware adapter layer.

## Leadshine CL2C-RS57 / 57CME12X-BZ

- Physical bus: RS485
- Protocol: Modbus RTU
- Verified serial settings on the lab driver: `9600 8N1`
- Supported function codes:
  - `0x03`: read holding registers
  - `0x06`: write single register
  - `0x10`: write multiple registers
- CRC: Modbus CRC-16, low byte first

Useful registers:

| Register | Meaning |
| --- | --- |
| `0x00F` | `Pr0.07`, software force enable |
| `0x6002` | trigger register |
| `0x602A` | command position high, read only |
| `0x602B` | command position low, read only |
| `0x602C` | motor position high, read only |
| `0x602D` | motor position low, read only |
| `0x6200` | PR0 mode |
| `0x6201` | PR0 position high |
| `0x6202` | PR0 position low |
| `0x6203` | PR0 speed, rpm |
| `0x6204` | PR0 acceleration, ms/1000 rpm |
| `0x6205` | PR0 deceleration, ms/1000 rpm |
| `0x6206` | PR0 dwell time |
| `0x6207` | PR0 special trigger, mapped to trigger register |

PR0 absolute position command:

1. `0x6200 = 0x0001`
2. `0x6201 = target_position_high`
3. `0x6202 = target_position_low`
4. `0x6203 = speed_rpm`
5. `0x6204 = accel_ms_per_1000rpm`
6. `0x6205 = decel_ms_per_1000rpm`
7. trigger motion with `0x6002 = 0x0010`

The manual example uses function `0x06` writes and then triggers with `0x6002 = 0x0010`.
The lab driver accepted the `0x6200` through `0x6207` multi-register write, but did not
move until the separate `0x6002 = 0x0010` trigger was sent. Software force enable
`0x000F = 0x0001` was also required before the first PR move.

Linear conversion:

```text
0.1 m = 100000 pulses
1.0 m = 1000000 pulses
```

So each linear module currently uses:

```yaml
position_scale: 1000000.0
```

## RobStride RS04 Private CAN

- Physical bus: CAN
- Bitrate: 1 Mbps
- Private protocol frame type: extended CAN frame
- Extended ID layout:
  - bits `28..24`: communication type
  - bits `23..8`: data field, commonly master ID
  - bits `7..0`: target motor CAN ID

The code builds this as:

```text
extended_id = (mode << 24) | (master_id << 8) | target_can_id
```

With the default master ID `0xFD`, motor `1` produces:

```text
enable frame extended ID: 0x0300FD01
type 18 write extended ID: 0x1200FD01
```

Current single-arm CAN IDs:

| Joint | CAN ID |
| --- | ---: |
| big arm joint | 1 |
| small arm joint | 2 |
| wrist joint | 3 |

Direction verification after final mechanical assembly on 2026-07-18. The
observation viewpoint is above the mechanism looking down along the joint Z
axes:

| Joint | CAN ID | Tested command | Observed direction |
| --- | ---: | --- | --- |
| upper_arm_1_joint1 | 1 | software `+0.10 rad` after setting `position_scale=-1` | counterclockwise |
| upper_arm_1_joint2 | 2 | software `+0.10 rad` with `position_scale=-1` | counterclockwise |
| upper_arm_1_end_effector_joint | 3 | software `-0.10 rad` with `position_scale=-1` | clockwise; therefore software-positive is counterclockwise |

All three software-positive directions are now counterclockwise from this fixed
viewpoint, matching the URDF `axis xyz="0 0 1"` right-hand-rule direction. Raw
motor-positive motion was clockwise for all three installed motors, so all three
configured `position_scale` values are negative.

### Upper arm 1 all-CSP trial (2026-07-18)

`upper_arm_1_joint2` was changed from sampled PP to 50 Hz CSP so all three CAN
joints use one synchronized septic reference. The first station feed/retract
trial used `speed_scale=0.25`; telemetry is saved in:

```text
output/upper_arm1_all_csp_station1_trial2.csv
```

Position-derived peak velocities were approximately `0.063`, `0.245`, and
`0.175 rad/s` for CAN IDs 1, 2, and 3. Peak tracking errors were `0.0048`,
`0.0127`, and `0.0139 rad`. After motion, five-second position peak-to-peak
values were below `0.0006 rad` on every axis, so there was no measurable
sustained position oscillation. CAN ID 1 reported zero `mechVel` while moving,
and CAN ID 3 reported noisy non-zero `mechVel` while stationary; use
position-derived velocity for those two motors. Three-motor telemetry at 5 Hz
per motor produced read failures while 50 Hz CSP streaming was active, so later
diagnostic runs should reduce the per-motor telemetry rate or isolate one motor.

### CAN ID 2 stepped-motion timing fix (2026-07-18)

The visible clock-hand-like stepping on CAN ID 2 was traced to command timing,
not to a reversal, wraparound, or non-monotonic joint-2 target. The previous
piecewise resampler restarted its sample clock at every MoveIt waypoint and
also forced every original waypoint into the output. With 83 source points,
that created many pairs of commands inside one nominal 10 ms control cycle.
The USB-CAN callback could then replay the resulting backlog in bursts. CAN ID
2 made the defect most visible because it drives the loaded small-arm link.

The hardware playback path now:

- resamples each complete segment on one integer-indexed time grid;
- emits the final segment endpoint exactly once;
- completes CSP mode, speed-limit, enable, and initial-position setup before
  starting the trajectory clock;
- keeps only the newest pending CAN stream message and drops timestamped CSP
  messages older than 50 ms instead of replaying stale targets;
- defers synchronous position/velocity telemetry reads while CSP streaming is
  active; this adapter uses one serial callback, so active reads would otherwise
  block commands for tens of milliseconds and disturb the motion being measured.

For the acceleration-limited first-station trajectory at 100 Hz and
`speed_scale=0.5`, offline verification produced zero duplicate timestamps and
zero intervals below 5 ms. Segment 3 intervals were 7.70--10.00 ms (the short
interval is only the final endpoint remainder), and the joint-2 reference peak
speed was about 0.200 rad/s, below its configured 0.30 rad/s limit. A dry-run
ROS integration test confirmed that CAN preflight finishes before timed
playback.

The first physical confirmation with 2 Hz active ID2 telemetry showed why the
telemetry guard is required: synchronous parameter reads removed 63 of 3275
scheduled cycles and created 30--50 ms command gaps followed by short catch-up
intervals. Normal playback does not enable telemetry. With telemetry requested,
the driver now records it only during pauses and after motion by default. Set
`--telemetry-stream-guard 0` only for an intentionally intrusive diagnostic.

Useful private protocol types:

| Type | Meaning |
| --- | --- |
| `3` | motor enable |
| `4` | motor stop/reset |
| `18` / `0x12` | write mode parameter |

Useful parameter indexes:

| Index | Meaning |
| --- | --- |
| `0x7005` | `run_mode`, `1` PP, `2` speed, `3` current, `5` CSP |
| `0x7016` | `loc_ref`, target position in rad |
| `0x7017` | `limit_spd`, CSP speed limit in rad/s |
| `0x7018` | `limit_cur`, speed/position current limit |
| `0x701E` | `loc_kp`, CSP position loop kp |
| `0x701F` | `spd_kp`, speed loop kp |
| `0x7020` | `spd_ki`, speed loop ki |

CSP position setup/command sequence used by the adapter:

1. type `4`: disable motor
2. type `18`: write `0x7005 = 5`
3. type `18`: write and verify `0x7017 = limit_spd`
4. type `3`: enable motor
5. type `18`: write the initial `0x7016 = loc_ref`
6. after preflight acknowledgement, stream only `0x7016 = loc_ref`

Type `18` data layout:

- bytes `0..1`: parameter index, little-endian
- bytes `2..3`: zero
- bytes `4..7`: value, little-endian C representation

For float parameters, bytes `4..7` are IEEE-754 little-endian float.

## Lab USB-CAN Serial Adapter

The lab USB-CAN adapter enumerates as a CH340 serial device, for example
`/dev/ttyUSB2`. It does not support SocketCAN/SLCAN directly. Do not use
`slcand` or the SocketCAN `rs04_can_driver.py` path with this adapter.

Verified serial settings from the previous working script:

```text
port: /dev/ttyUSB2
baudrate: 921600
format: 8N1
```

The adapter serial frame for one extended CAN data frame is:

```text
41 54
serial_can_id_be[4]
dlc[1]
data[8]
0D 0A
```

Where:

```text
serial_can_id = (extended_can_id << 3) | 0x04
```

For example, RS04 CAN frame:

```text
extended_can_id = 0x1200FD01
data = 05 70 00 00 05 00 00 00
```

is sent on the USB-CAN serial adapter as:

```text
41 54 90 07 E8 0C 08 05 70 00 00 05 00 00 00 0D 0A
```
