// ---------------------------------------------------------------------------------------------------------------
// TVC flight computer configuration: Teensy 4.1 + BMI088 + BMP390, 2 x MG90S (gimbal) + SG90 (parachute release)
// Every number here is a starting point. Do the bench tests in docs/flight_software.md before any flight.
// ---------------------------------------------------------------------------------------------------------------
#pragma once

// ----- pins (docs/wiring.md) -----
#define PIN_SERVO_A      2      // outer gimbal ring, tilts about body x
#define PIN_SERVO_B      3      // inner gimbal ring (motor mount), tilts about body y
#define PIN_SERVO_DEPLOY 4      // SG90 that holds the nose-cone string
#define PIN_BUZZER       5      // active buzzer through a 2N7000
#define PIN_LED          13     // Teensy on-board LED
#define PIN_VBAT         A0     // battery through a 10k / 4.7k divider

// ----- sensors -----
// BMI088 I2C addresses: the accelerometer is 0x18 or 0x19 and the gyro 0x68 or 0x69, set by the SDO pins on the
// breakout. The driver tries both and reports what it found on the serial monitor.
#define I2C_CLOCK        400000
// Sensor axes -> rocket axes. Rocket: +z up the rocket (toward the nose), +x and +y are the gimbal axes (cad/).
// Default: the BMI088 breakout lies flat on the perfboard, chip side facing body +y, its x arrow pointing to the nose.
// Then body x = sensor y, body y = sensor z, body z = sensor x. Check it with bench test 1 and edit if needed.
// Each entry: {sensor axis index 0/1/2, sign}
#define IMU_MAP { {1, +1}, {2, +1}, {0, +1} }
#define BMP390_ADDR      0x77

// ----- control loop -----
#define LOOP_HZ          200            // control and logging rate in flight
#define PAD_LOG_HZ       10             // logging rate on the pad

// ----- gimbal geometry (cad/interference.txt) -----
// Small-angle servo turn per gimbal degree = lever / horn radius. The code uses the exact arcsine form.
#define LEVER_A_MM       26.9f          // ball on the outer ring to the x axis
#define HORN_A_MM        15.0f          // servo A horn hole used
#define LEVER_B_MM       26.9f          // ball on the motor mount to the y axis
#define HORN_B_MM        11.0f          // servo B horn hole used
#define GIMBAL_LIMIT_DEG 5.0f           // software limit; the mechanism reaches 7 deg

// ----- servo calibration (bench test 2) -----
#define SERVO_US_PER_DEG 10.0f          // MG90S: about 1000-2000 us for 100 deg. Measure yours.
#define SERVO_A_CENTER   1500           // trim so the motor is straight (bench test 3)
#define SERVO_B_CENTER   1500
#define SERVO_A_DIR      (+1)           // +1 or -1: set so that a positive gimbal command tilts the ring the
#define SERVO_B_DIR      (+1)           //   right way (bench test 4, the "sign test")
#define DEPLOY_HOLD_US   1000           // deploy servo: horn holds the string loop
#define DEPLOY_OPEN_US   2000           // deploy servo: horn swings clear, string slips off

// ----- controller (docs/flight_software.md, "Starting gains") -----
// Gimbal command (deg) = KP * tilt (deg) + KI * integral(tilt) (deg*s) + KD * body rate (deg/s)
#define KP               0.55f
#define KI               0.10f
#define KD               0.14f
#define I_LIMIT_DEG      3.0f           // anti-windup clamp on the integral term's output
#define RATE_LPF_HZ      30.0f          // low-pass on the gyro rate used by the D term

// ----- flight logic -----
// Launch and burnout use the accelerometer's axial reading (body z). Under thrust it is (thrust - drag) / mass,
// which stays positive (about +1 g even at a steady climb); after burnout it is -drag / mass, which is negative.
#define LAUNCH_G          1.30f         // axial specific force (g) that means the motor has lit...
#define LAUNCH_MS         80            // ...held for this long
#define BURN_TIME_S       19.8f         // G8ST-P certified burn time (ThrustCurve.org)
#define BURNOUT_G         0.20f         // axial specific force below this...
#define BURNOUT_MS        300           // ...for this long, after MIN_BURN_S, means burnout
#define MIN_BURN_S        3.0f
#define APOGEE_DROP_M     3.0f          // deploy when the filtered altitude is this far below its maximum
#define DEPLOY_AFTER_BURNOUT_S 4.0f     // or this long after burnout, whichever comes first
#define DEPLOY_MIN_S      3.0f          // never deploy before this long after launch
#define ABORT_TILT_DEG    35.0f         // tilt beyond this under power: centre the gimbal and deploy
#define ABORT_DEPLOYS     1             // 1: an abort also releases the parachute
#define LANDED_STILL_S    5.0f          // no altitude change for this long after deploy = landed
#define VBAT_DIVIDER      (14.7f / 4.7f)
#define VBAT_LOW          7.0f          // 2S LiPo: refuse to arm below this (3.5 V per cell)
