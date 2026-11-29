# TVC Mount

[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

A **2-axis thrust-vector-control (TVC) mount** for an **AeroTech G8ST-P** (29 mm single-use DMS motor), and the small
finless rocket built around it. Two micro servos tilt the motor a few degrees. A gyro-based flight computer uses that
tilt to keep the rocket pointing straight up for the whole 20-second burn.

The repository has the 3-D models, with an STL for every part plus the assembled and exploded mount and rocket. It
also has the parts list with prices, the battery choice, the wiring, the flight software, and a step-by-step build
guide.

> **Status:** design only. Not printed, assembled or flown. The CAD passes an overlap check and a full-deflection
> interference sweep ([`cad/interference.txt`](cad/interference.txt)). The firmware is syntax-checked and its
> attitude maths host-tested, but it has **not been compiled for or run on a Teensy yet**.

> ⚠️ **Read [docs/safety.md](docs/safety.md) before you buy the motor.** The G8ST-P is a slow, low-thrust motor
> (6.6 N average, 7.9 N peak, 157 g). This rocket's thrust-to-weight is only **≈ 1.6 (average) to 1.9 (peak)**, well under the ≈ 3:1
> minimum most clubs expect off a rod. The mount takes any 29 mm motor, and a higher-thrust one fixes this.

![cutaway](cad/rocket_cutaway.png)

## The mount

![tvc](cad/tvc_mount.png)

| | |
|---|---|
| **Gimbal** | Two rings on four MR63ZZ bearings and Ø3 mm steel pins. The **outer ring** tilts about x and the **motor mount** (inner ring) about y |
| **Range** | ±7° mechanical, ±5° in software |
| **Servos** | 2 × **MG90S** metal-gear micro servos above the motor, driving the rings through **M2 ball-link pushrods** |
| **Linkage** | servo A: 1.79° per gimbal degree (15 mm horn hole); servo B: 2.45° per degree (11 mm hole). The axes barely couple (0.5° of servo B at 7° of outer ring) |
| **Motor retention** | the forward end stops on a thrust lip; a split clamp collar with one M2 screw grips the aft end |
| **Heat** | motor mount + collar printed in ASA or PETG-CF, motor wrapped in foil tape (20 s burn) |
| **Checked** | no overlaps; clear at all eight ±7° corners; smallest gap 1.31 mm (ball link to tube) |

| Exploded mount | At its limits |
|---|---|
| ![](cad/tvc_exploded_3d.png) | ![](cad/tvc_deflection.png) |

## The rocket

| | |
|---|---|
| Length × diameter | **586 mm × 66 mm** (Estes BT-80 tube, printed tangent-ogive nose) |
| Liftoff mass | **≈ 440 g** from the CAD with solid prints; **≈ 410–430 g** as really printed |
| Motor | AeroTech G8ST-P: 130 Ns, 6.6 N average, 19.8 s burn, **plugged** (no ejection charge) |
| Stability | **no fins**: kept straight by TVC during the burn |
| Flight computer | **Teensy 4.1** (600 MHz, logs to micro-SD) |
| Gyro | **BMI088** 6-axis IMU (gyro + accelerometer) |
| Apogee | **BMP390** barometer, plus a 4 s burnout timer as backup |
| Recovery | 60 cm ripstop chute (sold as 24 in), pushed out by a spring when an **SG90** servo drops the nose-cone string. About 5 m/s (18 km/h) descent |
| Battery | **2S 7.4 V 300 mAh LiPo** → Pololu 5 V 2.5 A regulator ([why](docs/battery.md)) |

![exploded](cad/rocket_exploded_3d.png)

## How it stays straight

The flight computer integrates the gyro 200 times a second to know which way the rocket points. It splits the tilt
from vertical into the two gimbal axes, and a PID controller tilts the motor to push the tail back under the nose. The
tilt is computed in the rocket's own frame, so roll doesn't matter. The starting gains (KP 0.55, KI 0.10, KD 0.14)
come from a hand calculation with the CAD's mass properties: CG 74 mm above the pivot, pitch inertia 0.0079 kg·m². The
seven bench tests check every axis and sign before a motor goes in. Details:
**[docs/flight_software.md](docs/flight_software.md)**.

![wiring](cad/wiring_diagram.png)

## Cost

**≈ CA$482 for everything**: one motor, all electronics, gimbal hardware, airframe, recovery, filament, a LiPo charger.
That is **≈ CA$425** if you already have a charger and print everything in PETG. Each further flight is ≈ CA$61 for a
new single-use motor. Prices are in Canadian dollars, converted from US retail at 1 USD ≈ 1.42 CAD (mid-November
2026). The full priced list is in **[docs/parts_list.md](docs/parts_list.md)**.

| Group | CAD |
|---|---|
| Motor (G8ST-P) | 61.00 |
| Electronics (Teensy 4.1, BMI088, BMP390, regulator, 3 servos, 2S LiPo × 2, charger, SD, wiring) | 209.50 |
| Gimbal hardware (bearings, pins, ball links, rod) | 40.00 |
| Screws, screw eyes | 18.50 |
| Airframe (BT-80, launch lug) | 20.00 |
| Recovery (60 cm chute, Kevlar, spring) | 44.50 |
| Filament (PETG + ASA) | 57.00 |
| Foil tape, epoxy, CA, Velcro | 31.50 |
| **Total** | **482.00** |

## Documents

| Read | For |
|---|---|
| [docs/parts_list.md](docs/parts_list.md) | Everything to buy, with prices and the total |
| [docs/battery.md](docs/battery.md) | The battery, power budget and LiPo rules |
| [docs/build_guide.md](docs/build_guide.md) | Printing, assembly, wiring, firmware upload |
| [docs/flight_software.md](docs/flight_software.md) | How the control works, the gains, **the 7 bench tests**, the pre-flight checklist |
| [docs/safety.md](docs/safety.md) | Thrust-to-weight, certification, plugged motor, heat |
| [cad/README.md](cad/README.md) | The CAD: coordinates, stations, checks, design choices |
| [3-D viewer: rocket](cad/viewer_rocket.html) · [3-D viewer: exploded mount](cad/viewer_tvc_exploded.html) | Spin the models in a browser (download the file, then open it) |

## Files

```
cad/
  stl/                     one STL per part (print from these)
  tvc_assembled.stl        TVC mount, assembled
  tvc_exploded.stl         TVC mount, exploded
  rocket_assembled.stl     whole rocket, assembled
  rocket_exploded.stl      whole rocket, exploded
  viewer_*.html            interactive 3-D viewers
  bom.csv, interference.txt, mass_properties.txt
  build.py, drawings.py    the generator
firmware/tvc_flight/       Teensy 4.1 flight software (tvc_flight.ino, config.h, bmi088.h)
docs/                      parts list + cost, battery, build guide, flight software, safety
```

## Regenerate the CAD

```bash
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt
.venv/bin/python cad/build.py        # about 6 min
.venv/bin/python docs/make_parts_list.py
```

## Sources

- Motor data: [ThrustCurve.org, AeroTech G8ST](https://www.thrustcurve.org/motors/AeroTech/G8ST) (29 × 156 mm,
  157 g, 83 g propellant, 130 Ns, 6.6 N average, 7.9 N peak, 19.8 s)
- Motor price: [Wildman Rocketry, G8ST-P 29 mm DMS](https://wildmanrocketry.com/products/g8st-p-29mm-dms) (US$42.99)
- Exchange rate: about 1.42 CAD per USD in mid-November 2026 ([Trading Economics](https://tradingeconomics.com/canada/currency/news/601620))
