# Build guide

Order: print → gimbal → servo bay → into the tube → avionics → recovery → firmware → bench tests.
Item numbers in **(brackets)** match the balloons in [`cad/tvc_exploded_3d.png`](../cad/tvc_exploded_3d.png) and
[`cad/rocket_exploded_3d.png`](../cad/rocket_exploded_3d.png). Everything you need is in [parts_list.md](parts_list.md).

![exploded](../cad/tvc_exploded_3d.png)

## 1. Print the parts

All the STLs are in [`cad/stl/`](../cad/stl/), one per part, in mm. Use a 0.4 mm nozzle and no supports.

| Part (`cad/stl/…`) | Material | Orientation | Settings | Mass (solid) |
|---|---|---|---|---|
| `motor_mount.stl` | **ASA** or PETG-CF (heat side) | thrust lip on the bed | 0.16 mm, 4 walls, 40 % gyroid | 18 g |
| `clamp_collar.stl` | **ASA** | flat | 0.16 mm, 100 % | 2 g |
| `outer_ring.stl` | PETG | flat | 0.16 mm, 4 walls, 50 % | 9 g |
| `gimbal_frame.stl` | PETG | flat | 0.2 mm, 3 walls, 40 % | 8 g |
| `servo_mount.stl` | PETG | top disc on the bed | 0.2 mm, 3 walls, 25 % | 27 g |
| `avionics_sled.stl` | PETG | standing on its bottom ring | 0.2 mm, 3 walls, 30 % | 16 g |
| `bulkhead.stl` | PETG | flat | 0.2 mm, 4 walls, 40 % | 12 g |
| `pusher.stl` | PETG | flat | 0.2 mm, 100 % | 3 g |
| `nose_cone.stl` | PETG | base down | 0.2 mm, 2 walls, 0 % infill, 2 bottom layers | 34 g |

![parts](../cad/parts_sheet.png)

**After printing:**
- Ream the four **bearing seats** to Ø6.0. Two are in the gimbal frame (±x) and two in the outer ring (±y). The
  MR63ZZ bearings should press in with your thumb.
- Drill the four **pin holes** in the motor-mount bosses and outer-ring bosses to Ø2.9. The 3 mm pins should be a
  firm press fit. Drill the clearance holes the pins pass through to Ø3.4.
- Run a 1.6 mm drill into the two **ear holes** (stud holes for the bottom ball links). The M2 studs self-tap into them.
- Test-fit every part that goes in the tube: the frame, servo mount, sled rings and bulkhead should slide in with a
  thin film of epoxy. Sand them if they are tight.

## 2. Gimbal (items 1–9)

![tvc](../cad/tvc_mount.png)

1. **Frame bearings (1, 2).** Press an MR63ZZ into each of the gimbal frame's two outer seats (±x), from the outside,
   until it stops on the shoulder.
2. **Outer-ring bearings (2, 3).** Press an MR63ZZ into each of the outer ring's two outer seats (±y), from the outside.
3. **Inner pins (4, 5).** Put the motor mount inside the outer ring, with the pushrod ear (on the motor mount) pointing
   90° away from the ring's ear. Push a 3 × 8 pin through each outer-ring bearing into the motor-mount boss. A drop of
   CA on the pin's inner end only fixes it to the motor mount. **Check the motor mount swings freely about y.**
4. **Outer pins (4).** Put the outer ring inside the frame and push a pin from outside the frame, through each frame
   bearing, into the outer ring's boss. CA on the pin's inner end only. The pins' outer ends finish just inside the
   frame's outside diameter, so once the frame is in the tube, the tube stops them backing out.
5. **Free movement.** Both axes should swing to about ±7° under their own weight with no catching. If anything binds,
   find out why now.
6. **Clamp collar (6–8).** Slide the split collar onto the motor mount's slit skirt. Fit the M2 × 10 screw and nut,
   but leave it loose until the motor is in.

The motor (9) goes in last, at the field.

## 3. Servo bay (items 10–16)

1. **Centre the servos first.** Plug each MG90S into the Teensy (or a servo tester) and send 1500 µs. Then fit the
   single-arm horns (13):
   - **servo A**: horn pointing along +x (toward the motor mount's ear), using the **15 mm** hole;
   - **servo B**: horn pointing along −y, using the **11 mm** hole.
2. **Fit the servos (10–12).** Drop each servo into its pocket in the servo mount and screw its tabs to the tab plate
   with the M2 × 8 screws from the servo bag.
3. **Ball links (14).** Screw a ball stud into each ear: one on the outer ring, one on the motor mount. Fit a ball stud
   through each horn hole with an M2 nut behind it.
4. **Pushrods (15, 16).** Cut two 31 mm lengths of M2 threaded rod and thread a ball link onto each end. Adjust them to
   **38.0 mm ball centre to ball centre**. Snap them onto the balls. The final length adjustment comes in bench test 3.

## 4. Into the body tube (items 17, 18)

Cut the BT-80 tube to **420 mm**. From the **aft end**:

| Part | Its lower face, measured from the tube's aft end |
|---|---|
| gimbal frame | 83 mm |
| servo mount | 127 mm |
| avionics sled bottom ring | 166 mm (the sled is removable, see below) |
| launch lugs, both on the line opposite the two pushrods (225° from +x) | 100 mm and 310 mm |

1. Do a **dry run first**. With the pushrods connected, slide the whole gimbal + servo-mount stack in from the aft end.
   Check that the gimbal still swings. Draw a pencil line along the tube at the outer ring's pushrod ear, so the
   angle is right when you glue it.
2. Pull it out, put a thin ring of 5-minute epoxy inside the tube at each depth, slide the stack back in on the line,
   and check the gimbal swings again before the epoxy sets.
3. Glue the launch lugs on.
4. **Drill three Ø2 mm static-pressure holes** around the tube, 180 mm from the aft end (level with the barometer).
   The barometer needs outside air pressure to find apogee. Drill a hole for the power switch 250 mm from the aft
   end, and two Ø2.2 holes 272 mm from the aft end for the avionics retaining screws.

## 5. Avionics (items 19–27)

![wiring](../cad/wiring_diagram.png)

1. **Perfboard (20, 21).** Fit four M2 × 3 standoffs. Solder the Teensy 4.1 (22) on short headers. Mount the BMI088
   (23) **flat on the board with its x arrow pointing toward the nose**; that is the default `IMU_MAP`. Mount the
   BMP390 (24). Wire 3.3 V, GND, SDA (pin 18) and SCL (pin 19) to both sensors.
2. **Power.** On the back of the sled: battery (26) under a Velcro strap, and the D24V22F5 regulator (25). Wire the
   battery through the switch to the regulator. Wire the regulator's 5 V to the Teensy VIN and the servo rail, with
   the **470 µF capacitor** at the rail. Add the 10 k / 4.7 k divider from the battery to pin A0, and the buzzer
   through a 2N7000 on pin 5.
3. **Servo leads.** Run the two gimbal servo leads up through the holes in the servo mount's top disc. Use servo
   extensions with plugs so the sled can come out. Signal goes to pin 2 (A) and pin 3 (B).
4. **Deploy servo (27).** Screw the SG90 to the sled's shelf, horn under the bulkhead, on pin 4. Set it to the HOLD
   position (1000 µs) before fitting the horn, so the horn tip sits under the bulkhead's string hole.
5. **Bulkhead (28).** Fit the M4 screw eye (29, 30) and epoxy the bulkhead onto the sled's top ring. The sled and
   bulkhead now come out as one unit. Slide it in from the forward end, plug in the servo leads, and hold it with two
   M2 × 6 screws through the tube into the top ring. Take them out when you need to charge the battery.

## 6. Recovery (items 29–34)

1. Tie the Kevlar shock cord to the bulkhead's screw eye, and its other end to the nose cone's screw eye.
2. Spring (31) on the bulkhead, pusher plate (32) on the spring, then the folded **60 cm** parachute (33), with the
   cord Z-folded beside it.
3. **Release string.** Tie a loop of Kevlar thread to the nose's screw eye. It runs down through the pusher's centre
   hole, the spring and the bulkhead's string hole, and loops over the deploy servo's horn tip. Set its length so
   that **the nose is pulled fully home with the spring compressed**.
4. Bench test 6 ([flight_software.md](flight_software.md)): 10 clean releases in a row.

## 7. Firmware

1. Install the Arduino IDE and **Teensyduino** (PJRC). In the library manager, install **Adafruit BMP3XX Library**.
2. Open `firmware/tvc_flight/tvc_flight.ino`. Choose **Tools → Board → Teensy 4.1**, at 600 MHz, and upload.
3. Do **all seven bench tests** in [flight_software.md](flight_software.md), with **no motor**, and edit `config.h` as
   they tell you. **Test 4 (signs) decides whether the rocket corrects itself or flips over.**

## 8. The motor (at the field)

1. Wrap the G8ST-P in one layer of aluminium foil or Kapton tape.
2. Slide it up into the motor mount from below until its forward end **stops against the thrust lip**.
3. Tighten the clamp collar's M2 screw until the motor can't slide. Don't crush the slit skirt.
4. Follow the pre-flight checklist in [flight_software.md](flight_software.md), and the RSO.
