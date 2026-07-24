# feetech_hardware

`ros2_control` `SystemInterface` plugin for the four steering servos of the rover. Talks Feetech STS protocol (STS3215 / STS3250) over two half-duplex TTL serial buses.

Plugin class: `feetech_hardware/FeetechSystem` (exported in [feetech_hardware.xml](feetech_hardware.xml)).

## Bus / controller convention

The rover has **two URT-2 USB→TTL adapters, one per axle**. Each adapter exposes **two TTL connectors, but both are wired to the same internal UART** — they are parallel taps on one bus, not two independent buses. So each URT-2 carries exactly two servos (left + right of that axle).

| Bus index (code) | Role | udev symlink        | URDF parameter | Wheels |
|------------------|------|---------------------|----------------|--------|
| `bus_[0]`        | front | `/dev/feetech_front` | `device_front` | FL + FR |
| `bus_[1]`        | rear  | `/dev/feetech_rear`  | `device_rear`  | RL + RR |

The symlinks are created by the rules in `src/udev/99-feetech.rules`, which match each URT-2 by its USB serial number (`ATTRS{serial}`). Find your adapter's serial with:

```bash
udevadm info -a -n /dev/ttyUSB0 | grep '{serial}'
```

Then patch the rules file and reload:

```bash
sudo cp src/udev/99-feetech.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
```

## Servo ID convention

Within each URT-2 (one bus), IDs are assigned:

| Joint                      | Bus   | Default ID |
|----------------------------|-------|------------|
| `front_left_steer_joint`   | front | **1**      |
| `front_right_steer_joint`  | front | **2**      |
| `rear_left_steer_joint`    | rear  | **1**      |
| `rear_right_steer_joint`   | rear  | **2**      |

Rule of thumb: **left = ID 1, right = ID 2** on each URT-2. The pair `(1, 2)` repeats on front and rear because they are physically separate buses — IDs only need to be unique within one bus.

This matches the code default in `feetech_system.cpp`:

```cpp
joints_[i].servo_id = static_cast<uint8_t>(get_int(info_, defs[i].id_key, (i % 2) + 1));
```

and is made explicit in `rover_description/urdf/control/rover_ros2_control.urdf.xacro` (`fl_steer_id=1`, `fr_steer_id=2`, `rl_steer_id=1`, `rr_steer_id=2`).

### Factory default

STS3250 ships with **ID = 1**. Two factory-fresh servos on the same URT-2 will collide on every packet and nothing will be detected. Change one of them before plugging both:

```bash
# With ONLY the servo to rename connected:
python3 src/tars_robot/scripts/test_servo.py --id 1 --set-id 2
```

The script unlocks EEPROM (register 55), writes the new ID (register 5), re-locks, and verifies. Power-cycle the servo if the verification step fails.

## Sign and offset convention

The URDF currently ships all four joints with `sign = +1` and `offset = 0.0`. There is **no "right side is negative" rule** — polarity is dictated by how the servo is physically mounted. If an assembled wheel turns the wrong way, flip that joint's `*_sign` to `-1` rather than rewiring.

`offset_rad` compensates a mechanical zero that does not coincide with the servo's 2048 center count.

Both are applied in `SteerJoint::rad_to_counts` / `counts_to_rad` in `hardware/include/feetech_hardware/feetech_system.hpp`.

## Gear ratio

The steering uses a **2:1 reduction** between the servo shaft and the wheel axis. This is baked into `counts_per_radian`:

```
counts_per_radian = (4096 / 2π) × gear_ratio = 651.9 × 2 = 1303.8
```

Set in the URDF at `rover_ros2_control.urdf.xacro` (`<param name="counts_per_radian">1303.8</param>`). If you change the mechanical ratio, update that single parameter — the code does not need to know.

## URDF parameter reference

Set on `<hardware>` under `<ros2_control>`:

| Parameter              | Default           | Meaning |
|------------------------|-------------------|---------|
| `device_front`         | (required)        | Serial port for the front URT-2 |
| `device_rear`          | (required)        | Serial port for the rear URT-2 |
| `baud_rate`            | `1000000`         | Bus baud rate (must match servo EEPROM) |
| `center_position`      | `2048`            | Servo counts at 0 rad |
| `counts_per_radian`    | `651.9` (no gear) | Counts per rad of the joint (bake the gear ratio in) |
| `min_angle`            | `-π/2`            | Lower steering limit [rad] |
| `max_angle`            | `+π/2`            | Upper steering limit [rad] |
| `servo_speed`          | `2400`            | Goal-position speed (steps/sec) |
| `servo_acceleration`   | `50`              | Goal-position acceleration register |
| `{fl,fr,rl,rr}_steer_name`   | joint name from URDF | ROS joint name |
| `{fl,fr,rl,rr}_steer_id`     | `1,2,1,2`         | Servo ID on its bus |
| `{fl,fr,rl,rr}_steer_offset` | `0.0`             | Mechanical zero offset [rad] |
| `{fl,fr,rl,rr}_steer_sign`   | `+1`              | Mount polarity (+1 or -1) |

## Cabling notes

- **Do not power the servos from USB.** The URT-2 data line is TTL; servos need 6–8.4 V on VIN with a common GND tied to the adapter.
- Keep each URT-2 → servo TTL run **under ~2 m at 1 Mbaud**. Longer runs need lower baud rates; see comments in `hardware/include/feetech_hardware/sts_comms.hpp`.
- The bus has no termination resistor — keep daisy-chain stubs short.

## Bringing up a new servo from scratch

1. Connect **only one** factory servo.
2. Verify the bus:
   ```bash
   python3 src/tars_robot/scripts/test_servo.py --scan
   ```
3. If it answers at ID 1 and will be a *right* wheel, renumber it to 2:
   ```bash
   python3 src/tars_robot/scripts/test_servo.py --id 1 --set-id 2
   ```
4. Power-cycle, plug in its sibling (the left one, kept at ID 1), and confirm both show up:
   ```bash
   python3 src/tars_robot/scripts/test_servo.py --scan
   ```
5. Drive both live before wiring up ros2_control:
   ```bash
   python3 src/tars_robot/scripts/test_servo.py --ids 1,2 --interactive
   ```
6. Repeat on the second URT-2 for the other axle, and ensure its udev symlink points to `/dev/feetech_rear` (distinct `ATTRS{serial}` from the front one).
