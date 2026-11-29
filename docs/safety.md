# Safety, rules, and the motor's main limitation

## 1. The G8ST-P has very little thrust for this rocket

| AeroTech G8ST-P (ThrustCurve.org certified data) | |
|---|---|
| Diameter × length | 29 × 156 mm |
| Total mass / propellant | 157 g / 83 g |
| Total impulse | 130 Ns (a G) |
| Average / peak thrust | **6.6 N / 7.9 N** |
| Burn time | **19.8 s** |

This is a slow-burning, long-duration motor. The motor alone weighs 157 g, so even the bare motor has a
thrust-to-weight ratio of only about 5. Everything a TVC rocket has to carry (two servos, a flight computer, a battery,
a parachute and its release) adds about 250–280 g, even with the lightest parts:

| | Value |
|---|---|
| Liftoff mass from the CAD, printed parts counted solid | **≈ 440 g** |
| Realistic liftoff mass (prints at 60–80 % infill, plus wiring, glue and cord) | **≈ 410–430 g** |
| Thrust-to-weight at **peak** thrust | **≈ 1.9** |
| Thrust-to-weight at **average** thrust | **≈ 1.6** |
| Speed leaving a 1.8 m rod, at average thrust | **≈ 5 m/s (18 km/h)** |

**Most clubs and range safety officers expect at least about 3:1 for a rocket leaving a rod or rail, and 5:1 is the
usual rule of thumb.** This rocket is well below that. A rocket that slow off the rod is easily pushed by wind, and a
TVC fault in the first seconds leaves it with very little speed and very little height. **Ask your club's RSO before
you plan to fly this combination. They may refuse it, and they would be right to ask.**

What you can do:

1. **Keep the design and use a higher-thrust 29 mm motor.** The mount takes any 29 mm motor. The motor's forward end
   butts against the thrust lip, and it must be at least 130 mm long so the nozzle clears the end of the body tube.
   A 29 mm F or G with roughly 20–40 N average thrust gives 5:1 or better. Look on
   [ThrustCurve.org](https://www.thrustcurve.org) for the length and thrust. Then re-scale the gains: control power is
   proportional to thrust, so divide `KP` and `KD` by (new average thrust ÷ 6.6 N) as a starting point and re-test.
2. **Use the G8ST-P for tethered tests only.** Its 20 s burn makes it a very good motor for testing the gimbal on a
   restrained stand or a swivel rig: a long, gentle burn with plenty of time to watch the controller work.
3. **Save weight** if you still want to fly it: print at lower infill, use a lighter 2S 200 mAh pack, and replace the
   SG90 and spring with a lighter release. Each 20 g saved is worth about 0.1 in thrust-to-weight.

## 2. Certification and where you can fly

- In the US, a motor with **more than 62.5 g of propellant** is treated as a high-power motor under the NFPA codes that
  NAR and Tripoli follow, even when it is only a G. That is why the G8ST-P (83 g) is sold as "HP". You normally need a **NAR or Tripoli Level 1 certification** to buy it and fly it, and you
  fly it at a club launch, not in a park. Check the rules where you live.
- Tell the RSO that the rocket uses **active thrust-vector control, for keeping it vertical only**. Clubs set their own
  rules on actively stabilised rockets. Ask before you bring it.
- Fly only where the field's ceiling (waiver) allows. A rough hand estimate, not a simulation: at a steady climb of
  about 50 m/s (180 km/h) for 20 s, the rocket could pass **800 m**. Check it in OpenRocket with your real mass before
  you fly.
- Follow the NAR / Tripoli safety codes for the motor class you fly. Keep the minimum distance the RSO gives you.

## 3. The motor is plugged

The "-P" means the motor has **no ejection charge**. The parachute comes out only because the flight computer releases
it, so **a flight-computer failure means no parachute.** That is why:

- the firmware refuses to arm on any sensor, SD or battery fault (long repeating tone);
- the deploy fires on the barometer's apogee **or** a 4 s timer after burnout, whichever comes first;
- bench test 6 asks for 10 clean releases in a row.

## 4. Heat

The G8ST-P burns for about **20 seconds**. That is much longer than common TVC motors, and the case gets hot.

- Print the **motor mount and clamp collar in ASA or PETG-CF**, which soften around 100 °C, not PLA (≈ 60 °C).
- Wrap the motor in **one layer of aluminium foil tape or Kapton tape** before you slide it in. Line the motor mount's
  bore too if you print it in PETG.
- Do not handle the motor or the mount after a flight until they are cool.

## 5. LiPo battery

See [battery.md](battery.md): balance charger only, charge in a LiPo bag, never unattended, discard puffy packs, and
fly at 8.0–8.4 V.

## 6. On the bench

- **Never** do bench tests with a motor in the mount.
- Keep fingers out of the gimbal while it is powered. MG90S servos have enough torque to pinch.
- The spring-loaded nose can pop off hard. Point it away from people when you test the release.
