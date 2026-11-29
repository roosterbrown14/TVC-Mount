# Battery: 2S 7.4 V 300 mAh LiPo

**Use a 2-cell (2S) 7.4 V LiPo of about 300 mAh, rated 25C or more, about 19 g and 50 × 30 × 13 mm.** Fit it with an
XT30 or JST-PH 2.0 plug. It sits on the back of the avionics sled under a Velcro strap and feeds everything through the
Pololu D24V22F5 5 V step-down regulator.

| Why this battery | |
|---|---|
| **2S, not 1S** | MG90S servos are rated 4.8–6 V. A 1S cell (3.0–4.2 V) runs them weak and slow, and a servo current spike can brown out the Teensy on the same cell. 2S through a 5 V buck regulator gives a steady 5 V at any charge level. |
| **2S, not 3S** | 3S is heavier, and this rocket is already short of thrust ([safety.md](safety.md)). 2S has plenty of headroom above the regulator's dropout. |
| **300 mAh** | Hours of pad time (below) at 19 g. A 450 mAh pack adds about 8 g for nothing you need. |
| **25C or more** | 300 mAh × 25C = 7.5 A, against a worst case of about 1.3 A (both gimbal servos stalled). No voltage sag. |

## Power budget

The regulator puts out 5 V at about 90 % efficiency. Battery current = load power ÷ (0.9 × 7.6 V).

| Load (at 5 V) | On the pad | In flight (average) | Worst case (both servos stalled) |
|---|---|---|---|
| Teensy 4.1 at 600 MHz | 100 mA | 100 mA | 100 mA |
| BMI088 + BMP390 | 6 mA | 6 mA | 6 mA |
| micro-SD logging | 30 mA | 60 mA | 100 mA |
| 2 × MG90S gimbal servos | 20 mA (holding) | 300 mA (correcting) | 1400 mA |
| SG90 deploy servo | 10 mA (holding) | 10 mA | 250 mA (one pull) |
| **Total at 5 V** | **≈ 0.17 A** | **≈ 0.48 A** | **≈ 1.8 A** (regulator limit 2.5 A) |
| **From the battery** | **≈ 0.12 A** | **≈ 0.35 A** | **≈ 1.3 A** |

- **Pad time:** 80 % of 300 mAh is 240 mAh. At 0.12 A that lasts about **2 hours**. Plan on 30 minutes, which leaves a big margin.
- **Flight:** about 1 minute from launch to landing uses less than 10 mAh.

## Rules

- Charge it only with a **2S balance charger** at 1C (0.3 A) or less, in a LiPo bag, and never leave it unattended.
- Fly it at **8.0–8.4 V** (freshly charged). The firmware refuses to arm below **7.0 V** (3.5 V per cell) and gives a
  long repeating tone instead of 3 beeps.
- Store it at about 7.6 V (3.8 V per cell). Throw away any pack that is puffy, dented or hot.
- Put the **470 µF capacitor** across the 5 V servo rail, right at the servo connectors. It covers the current spikes
  when both servos start moving at once.
- The power switch goes in the battery's positive lead, before the regulator. Make it reachable through a hole in the
  body tube so you can arm the rocket on the pad.
