# Parts list and total cost

Prices are in **Canadian dollars**, converted from typical US retail prices (late 2026) at 1 USD ≈ 1.42 CAD
(mid-November 2026), for the pack size shown. Canadian store prices and shipping vary, so shop around; many items
come cheaper in multi-packs you'll use again. The machine-readable list is [`parts_cost.csv`](parts_cost.csv). The
CAD bill of materials, with every modelled part's mass and dimensions, is [`cad/bom.csv`](../cad/bom.csv).

## What to buy

| Group | Item | What to buy | Used | Pack | Price (CAD) | Notes |
|---|---|---|---|---|---|---|
| Motor | Motor | AeroTech G8ST-P 29 mm single-use DMS motor | 1 | 1 | 61.00 | Wildman Rocketry list price (US$42.99); plugged (no ejection charge). Needs Level 1 certification in the US (83 g propellant) |
| Electronics | Flight computer | PJRC Teensy 4.1 (without Ethernet chip) | 1 | 1 | 44.50 | 600 MHz; built-in micro-SD slot for the flight log |
| Electronics | IMU (gyro) | BMI088 6-axis IMU breakout (e.g. Seeed Grove BMI088) | 1 | 1 | 18.50 | Gyro + accel, I2C |
| Electronics | Barometer | Adafruit BMP390 breakout | 1 | 1 | 15.50 | Apogee detection |
| Electronics | Voltage regulator | Pololu D24V22F5 5 V 2.5 A step-down | 1 | 1 | 18.50 | Feeds servos and Teensy VIN |
| Electronics | Gimbal servos | MG90S metal-gear micro servo | 2 | 2 | 15.50 | Usually sold in 2- or 4-packs |
| Electronics | Deploy servo | SG90 micro servo | 1 | 1 | 4.50 | Moves once per flight |
| Electronics | Battery | 2S 7.4 V 300 mAh LiPo (25C or more) | 1 | 2 | 21.50 | Buy a 2-pack; ~19 g, ~50 x 30 x 13 mm |
| Electronics | Charger | 2S LiPo balance charger | 1 | 1 | 28.50 | Skip if you have one |
| Electronics | micro-SD card | 8-32 GB micro-SD | 1 | 1 | 8.50 | FAT32 |
| Electronics | Perfboard | 50 x 70 mm perfboard | 1 | 5 | 8.50 |  |
| Electronics | Small parts | Slide switch, active 5 V buzzer, 2N7000, 10k + 4.7k resistors, 470 uF 10 V capacitor | 1 | 1 | 8.50 |  |
| Electronics | Wire + connectors | Silicone wire, XT30 or JST-PH pair, 2.54 mm headers, 3 servo extensions | 1 | 1 | 17.00 |  |
| Gimbal | Bearings | MR63ZZ 3 x 6 x 2.5 mm | 4 | 10 | 11.50 |  |
| Gimbal | Pivot pins | 3 x 8 mm steel dowel pins | 4 | 20 | 10.00 |  |
| Gimbal | Ball links | M2 ball links with ball studs | 4 | 10 | 13.00 | RC car / plane linkage |
| Gimbal | Pushrods | M2 threaded rod 100 mm (or 2 M2 pushrods) | 1 | 1 | 5.50 | Cut two 31 mm lengths |
| Hardware | Screws | M2 screw, nut and standoff kit | 1 | 1 | 14.00 | M2 x 8, M2 x 10, M2 nuts, M2 x 3 standoffs |
| Hardware | Screw eyes | M4 screw eye + nut | 2 | 2 | 4.50 | Shock-cord anchors |
| Airframe | Body tube | Estes BT-80 body tube (cut to 420 mm) | 1 | 1 | 17.00 | Ø65.0 ID / Ø66.0 OD |
| Airframe | Launch lug | 6.4 mm launch lug (sold as 1/4 in) | 1 | 1 | 3.00 | Two 50 mm pieces |
| Recovery | Parachute | 60 cm ripstop-nylon parachute (sold as 24 in) | 1 | 1 | 20.00 | ~5 m/s (18 km/h) descent at 330 g |
| Recovery | Shock cord | Kevlar shock cord 1.5 m (45 kg breaking strength) | 1 | 1 | 13.00 | Plus Kevlar thread for the release loop |
| Recovery | Spring | Compression spring assortment (need ~Ø20 x 60 mm) | 1 | 1 | 11.50 |  |
| Printing | PETG filament | PETG 1 kg spool | 1 | 1 | 28.50 | The build uses about 150 g |
| Printing | ASA filament | ASA or PETG-CF 0.5-1 kg | 1 | 1 | 28.50 | Motor mount + clamp collar (heat side). PETG works if you add the foil heat shield |
| Consumables | Heat shield | Aluminium foil tape or Kapton tape | 1 | 1 | 10.00 | Wrap the motor and the inside of the motor mount |
| Consumables | Glue | 5-minute epoxy + medium CA | 1 | 1 | 17.00 |  |
| Consumables | Velcro | Velcro strap 20 mm | 1 | 1 | 4.50 | Holds the battery |

## Total cost

| Group | Cost (CAD) |
|---|---|
| Motor | 61.00 |
| Electronics | 209.50 |
| Gimbal | 40.00 |
| Hardware | 18.50 |
| Airframe | 20.00 |
| Recovery | 44.50 |
| Printing | 57.00 |
| Consumables | 31.50 |
| **Total** | **482.00** |

- **≈ CA$482 for everything**, including one G8ST-P motor, a LiPo charger and a spool each of PETG and ASA.
- **≈ CA$425** if you already have a 2S charger and print the heat-side parts in PETG with the foil heat shield.
- **Each extra flight costs ≈ CA$61** for a new G8ST-P (it is single-use), plus a little Kevlar thread.
- Not included: tools (soldering iron, drill bits, files), a launch controller, NAR or Tripoli membership and the
  Level 1 certification ([safety.md](safety.md)). The motor comes with its igniter; check the box.

## Printed parts (filament only)

| Part | Material | Mass, solid | STL |
|---|---|---|---|
| motor_mount | ASA / PETG-CF | 16.4 g | [`cad/stl/motor_mount.stl`](../cad/stl/motor_mount.stl) |
| clamp_collar | ASA / PETG-CF | 2.1 g | [`cad/stl/clamp_collar.stl`](../cad/stl/clamp_collar.stl) |
| outer_ring | PETG | 9.1 g | [`cad/stl/outer_ring.stl`](../cad/stl/outer_ring.stl) |
| gimbal_frame | PETG | 7.7 g | [`cad/stl/gimbal_frame.stl`](../cad/stl/gimbal_frame.stl) |
| servo_mount | PETG | 27.0 g | [`cad/stl/servo_mount.stl`](../cad/stl/servo_mount.stl) |
| avionics_sled | PETG | 16.1 g | [`cad/stl/avionics_sled.stl`](../cad/stl/avionics_sled.stl) |
| bulkhead | PETG | 11.6 g | [`cad/stl/bulkhead.stl`](../cad/stl/bulkhead.stl) |
| pusher | PETG | 4.5 g | [`cad/stl/pusher.stl`](../cad/stl/pusher.stl) |
| nose_cone | PETG | 33.7 g | [`cad/stl/nose_cone.stl`](../cad/stl/nose_cone.stl) |
| **Total** | | **128 g** (≈ 90 g as printed) | |

