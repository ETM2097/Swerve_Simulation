# Steering Calibration Guide

How to calibrate the four steering servos of the rover so that a commanded angle of **0 rad** points every wheel straight ahead, and positive commands turn each wheel in the expected direction.

Two knobs per joint, both live in the URDF (`rover_description/urdf/control/rover_ros2_control.urdf.xacro`):

| Parameter          | What it does                                  | When to touch it |
|--------------------|-----------------------------------------------|------------------|
| `*_steer_sign`     | Flips rotation direction (`+1` or `-1`)       | If positive command rotates the wheel the wrong way |
| `*_steer_offset`   | Shifts the zero position, in wheel radians    | If the wheel is not exactly straight when commanded 0 |

Both are applied inside [feetech_system.hpp:32-44](hardware/include/feetech_hardware/feetech_system.hpp#L32-L44):

```cpp
double corrected = rad * sign + offset_rad;
int    raw       = center + corrected * counts_per_radian;
```

So **sign first, then offset**. Always calibrate them in that order.

## Order of operations

1. **IDs** — make sure every servo has the ID the URDF expects (left=1, right=2 per bus). See `README.md`.
2. **Sign** — test each wheel in isolation and flip `*_steer_sign` until positive = CCW (left) as seen from above.
3. **Offset** — with all signs correct, align wheels by hand, read counts, compute offset, paste into URDF.
4. **Verify** — bring up `ros2_control`, command 0 rad, confirm all wheels point straight.

Doing sign after offset forces you to recalibrate offset, because flipping sign flips which way offset pushes.

## Step 1 — Sign calibration

For each servo, one at a time:

```bash
python3 src/tars_robot/scripts/test_servo.py --id <ID> --move-angle 15
```

- Wheel turns **left** (CCW from above) → `*_steer_sign = +1` (default). Good.
- Wheel turns **right** (CW from above) → `*_steer_sign = -1` in the URDF.

Bring the wheel back with `--move-angle -15` to confirm symmetry, then `--move-center`.

Repeat for the four wheels and update the four `*_steer_sign` params.

## Step 2 — Offset calibration

### 2a. Physically align the wheels

Release torque so you can move them by hand:

```bash
python3 src/tars_robot/scripts/test_servo.py --ids 1,2 --disable   # front URT-2
python3 src/tars_robot/scripts/test_servo.py --ids 1,2 --disable --port /dev/feetech_rear   # rear URT-2
```

Rotate each wheel until it points **straight ahead**. Use a straightedge, a laser line, or sight down the chassis. The more accurately you do this, the less you will fight it later.

> Keep the robot lifted or on a level surface so the wheels are free to rotate.

### 2b. Read the raw counts

With the wheels held in place, read position:

```bash
python3 src/tars_robot/scripts/test_servo.py --ids 1,2
# Then for the rear bus:
python3 src/tars_robot/scripts/test_servo.py --ids 1,2 --port /dev/feetech_rear
```

The status block prints something like:

```
Position: 2063 counts (+1.1 deg output shaft)
```

Write down the `counts` value for each of the four servos.

### 2c. Compute the offset

For each joint:

```
offset_rad = (counts_in_straight_position − 2048) / counts_per_radian
```

With the default gearing `counts_per_radian = 1303.8`:

| Measured counts | offset_rad           |
|-----------------|----------------------|
| 2048            | `0.0`                |
| 2063            | `(2063-2048)/1303.8 = +0.01151` |
| 2031            | `(2031-2048)/1303.8 = -0.01304` |
| 2100            | `+0.03988`           |

Sign note: the formula already bakes in the right sign, **do not** multiply by `*_steer_sign` — the driver does it internally.

### 2d. Paste into the URDF

Edit [rover_ros2_control.urdf.xacro](../../rover_description/urdf/control/rover_ros2_control.urdf.xacro) (around line 127):

```xml
<param name="fl_steer_offset">0.01151</param>
<param name="fr_steer_offset">-0.01304</param>
<param name="rl_steer_offset">0.00230</param>
<param name="rr_steer_offset">-0.00921</param>
```

## Step 3 — Verify

Rebuild and relaunch your ros2_control stack, then command 0:

```bash
# Example — adapt to your controller / topic
ros2 topic pub --once /steering_controller/commands \
  std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 0.0]}"
```

All four wheels should snap to straight. A positive command (`+0.5` rad ≈ 29°) should turn each wheel the same way (CCW from above).

If a wheel is consistently off by the **same** amount after commanding 0, your physical alignment in step 2a was off — redo it. If two wheels error in **opposite** directions, one of them likely has a wrong `*_steer_sign`.

## When to re-calibrate

- After swapping a servo.
- After remounting a servo horn / steering arm on a different spline tooth.
- After a crash that might have slipped the horn.
- If you change `counts_per_radian` (e.g. different gearing) — offsets scale with it and must be recomputed.

## Rules of thumb

- Expect offsets in the range **±0.05 rad** (±~3°). Much larger means the horn is mounted on the wrong tooth — fix it mechanically instead of compensating by software, you will lose steering range otherwise.
- Always calibrate **sign before offset**. Flipping sign changes the frame the offset is expressed in.
- The URDF is the single source of truth for sign and offset. Do **not** use the STS `Position Correction` register (addr 31) — it buries the calibration in EEPROM where neither ROS nor the next maintainer can see it.
- `offset` is in **wheel radians**, not servo counts or servo radians. With the 2:1 gear, a 1-count servo shift ≈ 0.5 count of wheel angle — don't be surprised if small offsets (0.001 rad) matter visibly.

## Troubleshooting

| Symptom | Likely cause |
|---|---|
| Wheel points straight at 0 rad but turns the wrong way at +0.1 rad | `*_steer_sign` inverted |
| Two wheels on the same axle toe-in or toe-out at 0 rad | offsets not calibrated or one sign flipped |
| Wheel overshoots limits at max steer | offset too large — remount horn, don't compensate |
| Offset drifts between power cycles | the servo zero counts is stable; if it isn't, you have a loose horn or bad power (brownout resets corrupt readings) |
