# CAD: TVC mount and rocket

**A design, not built or flown.** [`build.py`](build.py) (manifold3d + trimesh) generates every part from the
parameters in its `Cfg` class. [`drawings.py`](drawings.py) draws the renders. All dimensions are in millimetres.

| Output | What it is |
|---|---|
| `stl/*.stl` | One watertight STL per unique part (34), each at its own origin: centred in x and y, base at z = 0 |
| **`tvc_assembled.stl`**, **`tvc_exploded.stl`** | The TVC mount on its own: motor, gimbal, servos, linkage, servo bay. Assembled, and exploded |
| **`rocket_assembled.stl`**, **`rocket_exploded.stl`** | The whole rocket, assembled and exploded |
| [`viewer_rocket.html`](viewer_rocket.html), [`viewer_tvc_exploded.html`](viewer_tvc_exploded.html) | Interactive 3-D viewers (Plotly, loads from a CDN). Click a legend entry to hide a part |
| `bom.csv` | Every modelled part: quantity, material, mass, key dimensions, envelope, how to make it |
| `interference.txt` | Overlap check, the ±7° deflection sweep, clearances, linkage ratios |
| `mass_properties.txt` | Mass, CG and inertia at liftoff and burnout (used for the controller gains) |
| `rocket_cutaway.png` | Labelled render with the front half of the airframe removed |
| `tvc_mount.png` | The gimbal, servos and linkage, labelled |
| `tvc_exploded_3d.png`, `rocket_exploded_3d.png` | Exploded renders with numbered balloons (the build-guide order) |
| `tvc_deflection.png` | The gimbal at its limits |
| `parts_sheet.png` | Every printed part with its size, material, print settings and mass |
| `wiring_diagram.png` | Battery, regulator, Teensy, sensors, servos |

The assembled and exploded STLs are decimated so they stay small. The per-part STLs in `stl/` are the full-resolution
reference geometry: **print from those.**

## Coordinates

- **+z** runs up the rocket toward the nose. **z = 0 is the gimbal pivot**, where both gimbal axes cross.
- The **outer ring** tilts about **x**, driven by servo A through the ear on the ring's +y side.
- The **motor mount** (inner ring) tilts about **y**, driven by servo B through the ear on its +x side.
- Because each pushrod attaches on the *other* ring's axis, the two axes barely couple: moving the outer ring 7° moves
  servo B by only 0.5°.

| Station (z, mm) | What is there |
|---|---|
| −126 | motor nozzle |
| −90 | aft end of the body tube |
| −50 … +33 | motor mount (the motor's forward end stops on the thrust lip at +30) |
| −7 … +4 | gimbal frame, bonded in the tube |
| 37 … 76 | servo mount (servo horns at z = 50) |
| 76 … 184 | avionics sled |
| 184 … 187 | bulkhead |
| 187 … 223 | spring (compressed) and pusher plate |
| 225 … 289 | parachute |
| 305 … 330 | nose shoulder |
| 330 … 460 | nose cone (tangent ogive, 130 mm) |

## Checks ([`interference.txt`](interference.txt))

1. **Overlaps.** Every pair of the 59 placed parts is boolean-intersected. Result: **no interferences.** Parts that
   touch by design are skipped: pins in bearings, studs in holes, rods in ball links.
2. **Deflection sweep.** The moving parts are rebuilt at all eight corners and edges of the ±7° square. At each one,
   the servos turn to follow and the pushrods are re-drawn, and every moving part is checked against the whole TVC
   mount and the body tube. Result: **clear at every corner.** The ball-to-ball pushrod length stays within 0.11 mm
   of 38.00 mm, so the linkage geometry is consistent.
3. **Clearances.** These are exact mesh distances, the worst over the four ±7° corners. The firmware stops at ±5°,
   which leaves more room.

| | Smallest gap (mm) |
|---|---|
| ball link B / A to the body tube | 1.31 / 1.34 |
| motor to the tube's aft edge | 2.06 |
| clamp collar to the tube | 1.82 |
| motor-mount tube to pushrod B | 2.07 |
| ball links to the gimbal frame | 1.59 (B), 1.84 (A) |
| outer ring to frame / motor mount to outer ring | 0.50 / 0.56 (boss faces, on the axis: constant) |

## Design choices

- **Two rings on bearings.** Four MR63ZZ bearings and 3 mm steel pins keep the gimbal friction low, so the servos
  aren't fighting stiction. The pins are trapped: the inner pins by the outer ring's bearings, the outer pins by the
  body tube.
- **Ball-link pushrods.** These are vertical M2 rods with M2 ball links at both ends. Ball joints take up the small
  sideways motion of the ears as the rings tilt, so the rods never bind.
- **Servos above the motor.** The motor's forward end sits 30 mm above the pivot, so the servos fit in the 37–76 mm
  band, clear of the motor mount's swing.
- **Heat.** The motor mount and clamp collar are the only printed parts that touch the motor. Print them in ASA or
  PETG-CF, and wrap the motor in foil tape. It burns for 20 s.
- **Plugged motor → servo release.** The G8ST-P has no ejection charge. A spring-loaded pusher pushes the chute and nose
  out when the SG90 drops a string loop.

## Limitations

- Servos, boards, battery, chute and spring are simple envelopes, with masses from typical datasheets. Measure your
  own and re-run.
- Printed-part masses assume solid plastic, so the real parts are lighter.
- Threads are not modelled. Holes are drawn at the major diameter or at the self-tap pilot size.
- Wiring, the shock cord and the release string are not modelled.

## Regenerate

```bash
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt
.venv/bin/python cad/build.py          # about 6 min: STLs, BOM, all checks, viewers, renders
.venv/bin/python cad/build.py --fast   # about 1 min: STLs, BOM, viewers and the overlap check (no sweep, no renders)
```
