# hoverboard_hardware

ros2_control `SystemInterface` plugin for two EFeru hoverboard-firmware-hack-FOC controllers
driving a 4-wheel swerve chassis.

---

## Hardware overview

Two EFeru boards are used, each controlling a pair of drive wheels over a UART serial port:

```
Board 0 (front):  front_left  (L channel) + front_right (R channel)
Board 1 (rear) :  rear_left   (L channel) + rear_right  (R channel)
```

Each board is connected via a USB-UART adapter. Create udev symlinks so the port names
are stable across reboots:

```
/dev/hoverboard_front  →  front board
/dev/hoverboard_rear   →  rear  board
```

A reference udev rules file is provided in `udev/99-hoverboard.rules`.

---

## Serial protocol

The EFeru firmware communicates using a binary protocol over UART (115200 baud, 8N1).

### Command frame — 8 bytes, ROS2 → board

| Field      | Type    | Description |
|------------|---------|-------------|
| `start`    | uint16  | Magic marker `0xABCD` |
| `steer`    | int16   | `(cmd_left - cmd_right) / 2` in EFeru units |
| `speed`    | int16   | `(cmd_left + cmd_right) / 2` in EFeru units |
| `checksum` | uint16  | `start ^ steer ^ speed` |

The EFeru firmware operates in **SPEED mode** with a steer/speed mixing scheme:
```
Left  motor speed = speed + steer
Right motor speed = speed - steer
```

`send_command(left_cmd, right_cmd)` undoes this mixing so each wheel can be commanded
independently. Pass the desired EFeru-unit speed for each wheel directly.

### Feedback frame — 20 bytes, board → ROS2 (≈50 Hz continuously)

| Field        | Type    | Description |
|--------------|---------|-------------|
| `start`      | uint16  | Magic marker `0xABCD` |
| `cmd1`       | int16   | Echoed steer command |
| `cmd2`       | int16   | Echoed speed command |
| `speedR_meas`| int16   | Measured right motor speed [EFeru units] |
| `speedL_meas`| int16   | Measured left  motor speed [EFeru units] |
| `batVoltage` | int16   | Battery voltage × 100 (i.e. value / 100.0 = Volts) |
| `boardTemp`  | int16   | Board temperature × 10 (i.e. value / 10.0 = °C) |
| `hallPosR`   | int16   | Accumulated hall ticks, right motor (wraps at ±32767) |
| `hallPosL`   | int16   | Accumulated hall ticks, left  motor (wraps at ±32767) |
| `checksum`   | uint16  | XOR of all preceding fields |

> **Note:** The frame was expanded from the original 16-byte layout to 20 bytes by adding
> `hallPosR` and `hallPosL`. The firmware must be built with hall sensor feedback enabled.
> If the board sends 16-byte frames, every checksum will fail and `read_feedback()` will
> always return `false` — position and velocity states will never update.

### Hall sensor position tracking

Position is computed by accumulating the delta between successive `hallPosL`/`hallPosR`
readings rather than integrating velocity. This avoids drift and correctly handles the
`int16_t` wrap-around at ±32767 through two's-complement subtraction.

A typical hoverboard motor has 15 pole pairs → 6 hall states × 15 = **90 ticks per
mechanical revolution**. Override with the `hall_ticks_per_rev` URDF parameter if your
motor differs.

```
position [rad] += delta_ticks × (2π / hall_ticks_per_rev) × enc_sign
velocity [rad/s] = delta_ticks × (2π / hall_ticks_per_rev) × enc_sign / dt
```

---

## The motor mirroring problem

On a hoverboard the two motors are mounted facing each other (mirror image). When the EFeru
firmware receives `speed=+600, steer=0` it commands both motors at +600 in the firmware's
own motor frame. Physically **both wheels move forward**, as expected.

However, because the right motor is physically flipped, its hall sensors count in the
opposite direction relative to the robot's forward motion:

| Wheel  | Robot going forward | hall tick direction |
|--------|--------------------|--------------------|
| Left   | motor rotates +    | **positive** (+Δ)  |
| Right  | motor rotates −    | **negative** (−Δ)  |

The EFeru `send_command()` de-mixing already accounts for this on the **write path** —
passing the same positive speed to both channels makes both wheels go physically forward.
No sign inversion is needed there.

The problem appears on the **read path**. The `ffw_swerve_drive_controller` odometry
computes chassis velocity directly from wheel velocities:

```cpp
v_wheel = omega_w * wheel_radius;
vx_module = v_wheel * cos(steering_angle);
```

If the right wheel reports a **negative** velocity while going forward, the least-squares
solver averages two positive (FL, RL) and two negative (FR, RR) contributions and concludes
the chassis is stationary (or spinning). Nav2 then loses localization entirely.

### Why a single `sign` parameter cannot fix both paths

A naive `fr_sign = -1` would:
- ✅ Fix the read path: `−Δ × −1 = +Δ` → positive velocity going forward
- ❌ Break the write path: `cmd × −1 × speed_scale` → `send_command(+fl, −fr)` →
  EFeru steer ≠ 0, speed ≈ 0 → robot spins in place

The solution is to use **separate signs** for the two paths.

---

## URDF parameters

All parameters are declared inside the `<hardware>` block of the `<ros2_control>` tag.

### Required

| Parameter        | Example value              | Description |
|------------------|----------------------------|-------------|
| `device_front`   | `/dev/hoverboard_front`    | Serial port for the front board |
| `device_rear`    | `/dev/hoverboard_rear`     | Serial port for the rear board |
| `fl_wheel_name`  | `front_left_wheel_joint`   | Joint name as defined in the URDF |
| `fr_wheel_name`  | `front_right_wheel_joint`  | Joint name as defined in the URDF |
| `rl_wheel_name`  | `rear_left_wheel_joint`    | Joint name as defined in the URDF |
| `rr_wheel_name`  | `rear_right_wheel_joint`   | Joint name as defined in the URDF |

### Optional — serial

| Parameter    | Default | Description |
|--------------|---------|-------------|
| `baud_rate`  | 115200  | UART baud rate. Must match the firmware configuration |

### Optional — speed calibration

| Parameter     | Default | Description |
|---------------|---------|-------------|
| `speed_scale` | 19.1    | Conversion factor: `EFeru_units = cmd_rad_s × speed_scale`. Calibrate empirically by commanding a known velocity and measuring the actual wheel speed. For a ~450 RPM motor: `1000 / (450 × 2π/60) ≈ 21.2` |
| `hall_ticks_per_rev` | 90.0 | Hall ticks per full mechanical revolution. Typical hoverboard motor: 15 pole pairs × 6 states = 90 |

### Optional — command polarity (`*_sign`)

| Parameter  | Default | Description |
|------------|---------|-------------|
| `fl_sign`  | 1       | **Write path.** Multiplied into the velocity command before converting to EFeru units: `EFeru = cmd × sign × speed_scale`. Set to `−1` only if this motor is wired in reverse (left-side motors are normally `+1`). |
| `fr_sign`  | 1       | Same as above for front-right. Keep `+1` for a standard hoverboard — `send_command()` already handles the physical mirroring. |
| `rl_sign`  | 1       | Same as above for rear-left. |
| `rr_sign`  | 1       | Same as above for rear-right. Keep `+1` for a standard hoverboard. |

### Optional — encoder polarity (`*_enc_sign`)

| Parameter      | Default        | Description |
|----------------|----------------|-------------|
| `fl_enc_sign`  | = `fl_sign`    | **Read path only.** Multiplied into the hall tick delta before converting to rad: `Δrad = Δticks × ticks_to_rad × enc_sign`. Left motors are physically aligned with the ros2_control convention, so this is `+1`. |
| `fr_enc_sign`  | = `fr_sign`    | Same as above for front-right. **Must be `−1`** on a standard hoverboard: the right motor's hall counter runs backward relative to the joint convention. |
| `rl_enc_sign`  | = `rl_sign`    | Same as above for rear-left. Use `+1`. |
| `rr_enc_sign`  | = `rr_sign`    | Same as above for rear-right. **Must be `−1`** on a standard hoverboard. |

> **Why the `enc_sign` defaults to `*_sign`:** This preserves backward compatibility.
> If `fr_enc_sign` is omitted, it inherits the value of `fr_sign`. For a new setup,
> always set `*_enc_sign` explicitly.

### Minimal configuration for a standard hoverboard swerve robot

```xml
<ros2_control name="Chassis" type="system">
  <hardware>
    <plugin>hoverboard_hardware/HoverboardSystem</plugin>

    <param name="device_front">/dev/hoverboard_front</param>
    <param name="device_rear">/dev/hoverboard_rear</param>
    <param name="baud_rate">115200</param>

    <param name="fl_wheel_name">front_left_wheel_joint</param>
    <param name="fr_wheel_name">front_right_wheel_joint</param>
    <param name="rl_wheel_name">rear_left_wheel_joint</param>
    <param name="rr_wheel_name">rear_right_wheel_joint</param>

    <param name="speed_scale">21.2</param>
    <param name="hall_ticks_per_rev">90</param>

    <!-- Command polarity: +1 for all (send_command handles motor mirroring) -->
    <param name="fl_sign">1</param>
    <param name="fr_sign">1</param>
    <param name="rl_sign">1</param>
    <param name="rr_sign">1</param>

    <!-- Encoder polarity: right motors count backward relative to ros2_control convention -->
    <param name="fl_enc_sign">1</param>
    <param name="fr_enc_sign">-1</param>
    <param name="rl_enc_sign">1</param>
    <param name="rr_enc_sign">-1</param>
  </hardware>

  <joint name="front_left_wheel_joint">
    <command_interface name="velocity"/>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
  </joint>
  <!-- ... repeat for the other three joints ... -->
</ros2_control>
```

---

## Data flow summary

```
ffw_swerve_drive_controller
        │  cmd_vel (Twist)
        │  ↓ inverse kinematics
        │  wheel velocity commands [rad/s]
        ▼
HoverboardSystem::write()
    cmd [rad/s]  ×  cmd_sign  ×  speed_scale  →  EFeru units
    send_command(left, right)  →  steer/speed de-mixing  →  UART
        │
        │  (serial, ~50 Hz)
        ▼
HoverboardSystem::read()
    hallPosL / hallPosR  →  int16_t delta (wrap-safe)
    delta  ×  (2π / ticks_per_rev)  ×  enc_sign  →  pos [rad], vel [rad/s]
        │
        ▼
ffw_swerve_drive_controller
    odometry: vel [rad/s] + steering angle → chassis twist → /odom
        │
        ▼
    Nav2 / EKF (robot_localization)
```

---

## Testing

Use `scripts/test_hoverboard.py` to validate the protocol and hall sensors before
running the full stack:

```bash
# Read-only check (auto-detects port)
python3 test_hoverboard.py

# Verify hall sensors accumulate while spinning
python3 test_hoverboard.py --spin 100

# One wheel at a time
python3 test_hoverboard.py --spin-left 100
python3 test_hoverboard.py --spin-right 100
```

The spin test reports total hall ticks accumulated per wheel and warns if:
- A wheel shows zero ticks (sensor failure or wrong firmware frame size)
- A wheel's tick direction does not match the command sign

Expected result on a standard hoverboard:
- Left wheel: **positive** ticks for a positive command
- Right wheel: **negative** ticks for a positive command (correct — corrected by `enc_sign=-1`)
