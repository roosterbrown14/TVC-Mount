# Flight software and how the rocket stays straight

The rocket has **no fins**, so it is aerodynamically unstable. With nothing else, it would turn sideways within a
second of leaving the rod. It stays straight because the flight computer steers the motor: the motor sits in a 2-axis
gimbal, and tilting it a few degrees pushes the rocket's tail sideways, which turns the nose back to vertical.

Code: [`firmware/tvc_flight/`](../firmware/tvc_flight/). All the settings are in [`config.h`](../firmware/tvc_flight/config.h).

## The control loop (200 times a second)

```
BMI088 gyro ──► attitude quaternion ──► tilt from vertical ──► PID ──► gimbal angle ──► servo pulse
 (rad/s)        (integrated from the      (about body x and y)   (deg)    (outer ring x,     (µs)
                 gyro since launch)                                        inner ring y)
```

1. **Attitude.** On the pad, the accelerometer measures gravity, which levels the attitude, and the gyro bias is
   averaged out. From launch on, the attitude comes only from integrating the gyro. Under thrust the accelerometer no
   longer shows which way is down.
2. **Tilt.** The world's "up" direction is rotated into the rocket's frame. Its components give the tilt about the
   rocket's x axis (`tilt_x`) and y axis (`tilt_y`). These are the same two axes the gimbal turns about. Because the
   tilt is worked out in the rocket's own frame, **roll does not matter**: if the rocket rolls, the tilt simply moves
   from one gimbal axis to the other. The host test confirms this: tilt 10° about x, roll 90°, and the tilt reads −10°
   about y.
3. **PID.** For each axis: `gimbal = KP·tilt + KI·∫tilt dt + KD·rate`. The D term uses the gyro rate directly
   (low-passed at 30 Hz) rather than differentiating the tilt, which is much less noisy.
   - **Sign:** a positive tilt about +x needs a positive outer-ring angle. Tilting the motor by +δ about x puts the
     thrust at the pivot, 74 mm below the CG, at an angle that makes a torque of −T·L·sin δ about x. That torque turns
     the rocket back. The same holds for y.
4. **Servos.** The gimbal angle becomes a servo angle through the linkage, using the exact form
   `servo = asin(lever · sin(gimbal) / horn)`. Servo A: lever 26.9 mm, horn 15 mm (1.79° of servo per gimbal degree).
   Servo B: lever 26.9 mm, horn 11 mm (2.45°). The software limit is ±5°; the mechanism reaches ±7°.

## Starting gains (hand calculation from the CAD mass properties)

[`cad/mass_properties.txt`](../cad/mass_properties.txt) gives the pitch inertia and CG.

| | Liftoff | Burnout |
|---|---|---|
| Mass (printed parts counted solid) | 440 g | 357 g |
| CG above the gimbal pivot, L | 74 mm | 102 mm |
| Pitch / yaw inertia about the CG, I | 0.0079 kg·m² | 0.0063 kg·m² |
| Thrust T (G8ST-P average) | 6.6 N | 6.6 N |
| Control power b = T·L / I | **61 s⁻²** | **108 s⁻²** |

With `δ = KP·θ + KD·θ̇`, the rocket obeys `θ̈ = −b·(KP·θ + KD·θ̇)`. That is a spring and damper with natural frequency
√(b·KP) and damping ratio KD·b / (2·√(b·KP)). Choosing about 6 rad/s and a damping ratio of 0.7–0.8 at liftoff gives:

| Gain | Value | Liftoff: ω, ζ | Burnout: ω, ζ |
|---|---|---|---|
| `KP` | 0.55 | 5.8 rad/s | 7.7 rad/s |
| `KD` | 0.14 s | ζ = 0.74 | ζ = 0.98 |
| `KI` | 0.10 s⁻¹ | trims out a steady offset | |

- **Why the I term matters:** the CAD CG is 0.8 mm off the axis. A 0.8 mm offset at 6.6 N needs a steady 0.6° of
  gimbal to cancel, and the I term finds that angle. Its output is clamped at ±3° so it can't wind up.
- **Servo speed:** a 5° gimbal step means about 12° of servo travel, roughly 20 ms for an MG90S. That is well inside
  the 6 rad/s loop.
- **Where the numbers get shaky:** the thrust is not constant (ThrustCurve.org gives a 7.9 N peak), the rocket gets
  lighter, and the real inertia depends on how heavily you print. Treat these as a starting point, check them on the
  bench (test 5), and keep the logs from every flight.

## Flight states

| State | Entered when | What it does |
|---|---|---|
| CAL | power-on | sensor checks, battery check (≥ 7.0 V), 2 s gyro calibration. **The rocket must be still on the pad.** |
| PAD | calibrated: **3 beeps** | levels from gravity, tracks gyro bias, waits |
| POWERED | axial acceleration > 1.3 g for 80 ms | TVC active, logging at 200 Hz |
| COAST | axial acceleration < 0.2 g for 0.3 s (after 3 s), or 22.8 s after launch | gimbal centred |
| DESCENT | altitude 3 m below its maximum, **or** 4 s after burnout | deploy servo releases the nose; chute out |
| LANDED | altitude steady for 5 s | servos off, 2 beeps every 3 s |
| ABORT | tilt > 35° under power | gimbal centred, chute released (`ABORT_DEPLOYS`) |

**Why launch and burnout use the axial acceleration and not the total:** this motor's thrust is barely 1.6–1.9 times
the rocket's weight. In a steady climb, thrust minus drag equals weight, so the accelerometer reads about +1 g along
the rocket even while the motor burns. Right after burnout it reads −drag/mass, which is **negative**. Using the sign
of the axial reading separates the two cleanly. The magnitude alone could be about 0.8 g in both cases.

**Why deploy early:** without fins, the rocket tumbles after burnout. That is safe, because a tumbling rocket slows
quickly, but it should be on its parachute soon. The 4 s timer is a backup in case the barometer misses apogee.

## Bench tests (do all of them, in order, with the motor NOT installed)

Open the serial monitor at 115200 baud within 3 s of power-up and press any key to enter bench mode (`h` lists the
keys). Run on the battery, not just USB: the servos need the 5 V regulator.

1. **Axes (`t`).** The axes are drawn in the CAD: +y points from the axis toward the outer ring's pushrod ear, and +x
   toward the motor mount's pushrod ear. A positive rotation about +x moves the nose toward **−y**, and a positive
   rotation about +y moves the nose toward **+x**. So: lean the nose toward −y and `tilt_x` should go **positive**;
   lean it toward +x and `tilt_y` should go **positive**. If either is wrong, fix `IMU_MAP` in `config.h`.
2. **Sweep (`s`).** Both servos move smoothly through ±5°, with no binding, no pushrod touching anything, and no servo
   buzzing at the ends. If it binds, stop and find out why.
3. **Centre (`c`).** Press `c`. With a straightedge, check the motor mount is in line with the body tube. Adjust
   `SERVO_A_CENTER` and `SERVO_B_CENTER` in steps of 5 µs until it is.
4. **Signs (`x`, `y`).** `x` should tilt the **outer ring** +3° about +x: its +y side, where the pushrod-A ear is,
   goes **up** and the nozzle swings toward **+y**. `y` should tilt the **motor mount** +3° about +y: its +x side,
   where the pushrod-B ear is, goes **down** and the nozzle swings toward **−x**. If either goes the wrong way, flip
   `SERVO_A_DIR` or `SERVO_B_DIR`. **This is the test that decides whether the rocket corrects or flips
   itself over.**
5. **Closed loop (`g`).** Hold the rocket upright and lean it slowly. The nozzle exit should swing **away from the
   side the nose leans toward**: the exhaust points away from the lean, so the thrust pushes the tail toward the lean
   and gets it back under the nose, like moving your hand under a balanced broom. If the nozzle swings toward the
   lean, a sign is wrong. Go back to tests 1 and 4.
6. **Deploy (`d` / `D`).** With the nose fitted, string looped over the horn and spring compressed, press `d`: the
   nose must pop clear every time. Do it 10 times. Then `D` to reset.
7. **Log check.** Power-cycle, let it calibrate, shake the rocket, pull the card and open `FLTxxx.CSV`. You should see
   the pad lines at 10 Hz.

A tethered test is a good idea before the first free flight. Hang the rocket from a swivel above its CG, or mount it on
a gimbal stand, and fire a motor with the rocket restrained. Watch the gimbal respond. Do this only where you are
allowed to fire motors, and only with your club's help.

## Pre-flight checklist

- [ ] Battery 8.0–8.4 V, plugged in, switch OFF
- [ ] micro-SD in; last flight's file copied off
- [ ] Chute folded, Kevlar shock cord on both screw eyes, release string looped over the deploy horn, nose on, spring compressed
- [ ] Motor wrapped in one layer of foil tape, pushed up against the thrust lip, clamp collar screw tight
- [ ] Igniter in, but NOT connected to the launch controller yet
- [ ] On the pad: rocket vertical and **still**, switch ON → 1 long beep, 2 s calibration, **3 beeps** (armed)
- [ ] Long repeating tone = fault (sensor, SD or battery). Do not fly.
- [ ] Hook up the igniter last; follow the range safety officer
