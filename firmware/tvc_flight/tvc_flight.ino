// ---------------------------------------------------------------------------------------------------------------
// TVC flight computer for the AeroTech G8ST-P rocket (Teensy 4.1)
//
// Keeps the rocket pointing straight up during the ~20 s burn by tilting the motor on a 2-axis gimbal:
//   gyro -> attitude quaternion -> tilt of the rocket's axis from vertical (in body x / y)
//        -> PID -> gimbal angles (outer ring about x, inner ring about y) -> servo pulses
// Then detects burnout and apogee and pulls the parachute-release servo.
//
// States: CAL -> PAD -> POWERED -> COAST -> DESCENT -> LANDED   (ABORT: tilt too large under power)
// Bench mode: open the serial monitor (115200) within 3 s of power-up and type 'h'.
//
// Libraries: Teensyduino (Wire, Servo, SD), "Adafruit BMP3XX Library". Board: Teensy 4.1, 600 MHz.
// Written for this repo; NOT flight-proven. Do every bench test in docs/flight_software.md first.
// ---------------------------------------------------------------------------------------------------------------
#include <Wire.h>
#include <Servo.h>
#include <SD.h>
#include <Adafruit_BMP3XX.h>
#include "config.h"
#include "bmi088.h"

enum State { CAL, PAD, POWERED, COAST, DESCENT, LANDED, ABORT, BENCH };
const char *STATE_NAME[] = {"CAL", "PAD", "POWERED", "COAST", "DESCENT", "LANDED", "ABORT", "BENCH"};

BMI088 imu;
Adafruit_BMP3XX baro;
Servo servoA, servoB, servoD;
File flog;
bool sd_ok = false, baro_ok = false;

State state = CAL;
uint32_t t_launch_us = 0, t_burnout_us = 0, t_deploy_us = 0, t_last_us = 0, t_cond_ms = 0, t_still_ms = 0;
float q[4] = {1, 0, 0, 0};                   // attitude, body -> world (w, x, y, z)
float gbias[3] = {0, 0, 0};                  // gyro bias, rad/s
float rate_f[2] = {0, 0};                    // low-passed body rates x, y (rad/s)
float integ[2] = {0, 0};                     // PID integral, deg*s
float cmd[2] = {0, 0};                       // gimbal command, deg (x = outer ring, y = inner ring)
float alt0 = 0, alt = 0, alt_max = -1e9, alt_still = 0;
float acc_g[3], gyr[3], fs_g = 1.0f;         // body accel (g), body gyro (rad/s), specific force magnitude (g)
bool deployed = false;

// ----------------------------------------------------------------------------- helpers
float vbat() { return analogRead(PIN_VBAT) * (3.3f / 1023.0f) * VBAT_DIVIDER; }

void beep(int n, int on_ms = 80, int off_ms = 120) {
  for (int i = 0; i < n; i++) { digitalWrite(PIN_BUZZER, HIGH); delay(on_ms); digitalWrite(PIN_BUZZER, LOW); delay(off_ms); }
}

void readImu() {
  static const int8_t M[3][2] = IMU_MAP;
  float a[3], g[3];
  imu.readAccel(a[0], a[1], a[2]);
  imu.readGyro(g[0], g[1], g[2]);
  for (int i = 0; i < 3; i++) {
    acc_g[i] = a[M[i][0]] * M[i][1];
    gyr[i] = g[M[i][0]] * M[i][1] - gbias[i];
  }
  fs_g = sqrtf(acc_g[0] * acc_g[0] + acc_g[1] * acc_g[1] + acc_g[2] * acc_g[2]);
}

void qNormalize(float *p) {
  float n = sqrtf(p[0] * p[0] + p[1] * p[1] + p[2] * p[2] + p[3] * p[3]);
  for (int i = 0; i < 4; i++) p[i] /= n;
}

// integrate body rates (rad/s) over dt (s): q <- q * exp(0.5 * w * dt)
void qIntegrate(const float *w, float dt) {
  float wx = w[0], wy = w[1], wz = w[2];
  float th = sqrtf(wx * wx + wy * wy + wz * wz) * dt;
  float dq[4];
  if (th < 1e-9f) { dq[0] = 1; dq[1] = 0.5f * wx * dt; dq[2] = 0.5f * wy * dt; dq[3] = 0.5f * wz * dt; }
  else {
    float s = sinf(th / 2) / (th / dt);
    dq[0] = cosf(th / 2); dq[1] = wx * s; dq[2] = wy * s; dq[3] = wz * s;
  }
  float r[4] = {q[0] * dq[0] - q[1] * dq[1] - q[2] * dq[2] - q[3] * dq[3],
                q[0] * dq[1] + q[1] * dq[0] + q[2] * dq[3] - q[3] * dq[2],
                q[0] * dq[2] - q[1] * dq[3] + q[2] * dq[0] + q[3] * dq[1],
                q[0] * dq[3] + q[1] * dq[2] - q[2] * dq[1] + q[3] * dq[0]};
  for (int i = 0; i < 4; i++) q[i] = r[i];
  qNormalize(q);
}

// world "up" (0,0,1) expressed in the body frame: third row of the body->world rotation matrix
void upInBody(float *u) {
  float w = q[0], x = q[1], y = q[2], z = q[3];
  u[0] = 2 * (x * z - w * y);
  u[1] = 2 * (y * z + w * x);
  u[2] = 1 - 2 * (x * x + y * y);
}

// tilt of the rocket's axis from vertical, as rotations about body x and body y (deg).
// A rotation of +a about body x gives up_body = (0, sin a, cos a); about body y, up_body = (-sin a, 0, cos a).
void tiltXY(float &tx, float &ty, float &total) {
  float u[3];
  upInBody(u);
  tx = atan2f(u[1], u[2]) * RAD_TO_DEG;
  ty = atan2f(-u[0], u[2]) * RAD_TO_DEG;
  total = acosf(constrain(u[2], -1.0f, 1.0f)) * RAD_TO_DEG;
}

// level the quaternion from gravity (pad only: the accelerometer reads +1 g "up" when at rest)
void qFromGravity() {
  float ax = acc_g[0], ay = acc_g[1], az = acc_g[2];
  float n = sqrtf(ax * ax + ay * ay + az * az);
  ax /= n; ay /= n; az /= n;
  // rotation taking body "up" measurement onto world z: q = shortest arc from (ax,ay,az) to (0,0,1), as body->world
  float w = 1 + az, x = ay, y = -ax, z = 0;          // cross((a),(0,0,1)) = (ay, -ax, 0)
  if (w < 1e-6f) { w = 0; x = 1; y = 0; }
  q[0] = w; q[1] = x; q[2] = y; q[3] = z;
  qNormalize(q);
}

void writeServos(float gx_deg, float gy_deg) {
  gx_deg = constrain(gx_deg, -GIMBAL_LIMIT_DEG, GIMBAL_LIMIT_DEG);
  gy_deg = constrain(gy_deg, -GIMBAL_LIMIT_DEG, GIMBAL_LIMIT_DEG);
  float pa = asinf(constrain(LEVER_A_MM * sinf(gx_deg * DEG_TO_RAD) / HORN_A_MM, -1.0f, 1.0f)) * RAD_TO_DEG;
  float pb = asinf(constrain(LEVER_B_MM * sinf(gy_deg * DEG_TO_RAD) / HORN_B_MM, -1.0f, 1.0f)) * RAD_TO_DEG;
  servoA.writeMicroseconds(SERVO_A_CENTER + (int)(SERVO_A_DIR * pa * SERVO_US_PER_DEG));
  servoB.writeMicroseconds(SERVO_B_CENTER + (int)(SERVO_B_DIR * pb * SERVO_US_PER_DEG));
}

void deploy(const char *why) {
  if (deployed) return;
  servoD.writeMicroseconds(DEPLOY_OPEN_US);
  deployed = true;
  t_deploy_us = micros();
  if (sd_ok) { flog.printf("# DEPLOY %s t=%.3f\n", why, (t_deploy_us - t_launch_us) * 1e-6f); flog.flush(); }
}

void readBaro() {
  if (baro_ok && baro.performReading()) {
    float a = baro.readAltitude(1013.25f) - alt0;
    alt += 0.2f * (a - alt);                          // light low-pass
  }
}

void logLine(float dt, float tx, float ty, float tilt) {
  if (!sd_ok) return;
  float t = t_launch_us ? (micros() - t_launch_us) * 1e-6f : 0.0f;
  flog.printf("%.4f,%s,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f,%.5f\n", t,
              STATE_NAME[state], q[0], q[1], q[2], q[3], gyr[0], gyr[1], gyr[2], acc_g[0], acc_g[1], acc_g[2], tx, ty,
              tilt, cmd[0], cmd[1], alt, vbat(), dt);
}

// ----------------------------------------------------------------------------- calibration
void calibrateGyro(uint16_t n = 1000) {
  float s[3] = {0, 0, 0}, a[3] = {0, 0, 0};
  gbias[0] = gbias[1] = gbias[2] = 0;
  for (uint16_t i = 0; i < n; i++) {
    readImu();
    for (int k = 0; k < 3; k++) { s[k] += gyr[k]; a[k] += acc_g[k]; }
    delay(2);
  }
  for (int k = 0; k < 3; k++) { gbias[k] = s[k] / n; acc_g[k] = a[k] / n; }
  qFromGravity();
  if (baro_ok) {
    float sum = 0;
    for (int i = 0; i < 20; i++) { baro.performReading(); sum += baro.readAltitude(1013.25f); delay(25); }
    alt0 = sum / 20; alt = 0;
  }
}

// ----------------------------------------------------------------------------- bench mode
void benchHelp() {
  Serial.println(F("Bench mode. Keys:\n"
                   "  t  live tilt (tx, ty, total) and gyro: test 1 (axes) + test 5 (closed loop on the bench)\n"
                   "  c  centre both gimbal servos (test 3: trim SERVO_A/B_CENTER until the motor is straight)\n"
                   "  x  outer ring +3 deg for 2 s   X  -3 deg      y  inner ring +3 deg   Y  -3 deg  (test 4: signs)\n"
                   "  s  slow sweep of both axes to +/-GIMBAL_LIMIT (test 2: no binding)\n"
                   "  d  deploy servo open   D  deploy servo hold (test 6: release + spring)\n"
                   "  g  run the controller live on the bench, motor NOT installed (test 5)\n"
                   "  b  battery voltage     r  re-calibrate gyro     q  quit bench mode and reboot"));
}

void bench() {
  state = BENCH;
  benchHelp();
  servoD.writeMicroseconds(DEPLOY_HOLD_US);
  writeServos(0, 0);
  char mode = 0;
  uint32_t last = micros();
  while (true) {
    if (Serial.available()) {
      char c = Serial.read();
      switch (c) {
        case 'h': benchHelp(); break;
        case 'c': writeServos(0, 0); mode = 0; Serial.println("centred"); break;
        case 'x': writeServos(3, 0); delay(2000); writeServos(0, 0); break;
        case 'X': writeServos(-3, 0); delay(2000); writeServos(0, 0); break;
        case 'y': writeServos(0, 3); delay(2000); writeServos(0, 0); break;
        case 'Y': writeServos(0, -3); delay(2000); writeServos(0, 0); break;
        case 's':
          for (float a = 0; a < 6.283f * 2; a += 0.01f) {
            writeServos(GIMBAL_LIMIT_DEG * sinf(a), GIMBAL_LIMIT_DEG * cosf(a)); delay(10);
          }
          writeServos(0, 0); break;
        case 'd': servoD.writeMicroseconds(DEPLOY_OPEN_US); Serial.println("deploy OPEN"); break;
        case 'D': servoD.writeMicroseconds(DEPLOY_HOLD_US); Serial.println("deploy HOLD"); break;
        case 'b': Serial.printf("battery %.2f V\n", vbat()); break;
        case 'r': Serial.println("hold still..."); calibrateGyro(); Serial.println("done"); break;
        case 't': mode = 't'; break;
        case 'g': mode = 'g'; integ[0] = integ[1] = 0; Serial.println("controller live: tilt the rocket by hand"); break;
        case 'q': SCB_AIRCR = 0x05FA0004; break;       // reboot
      }
    }
    uint32_t now = micros();
    float dt = (now - last) * 1e-6f;
    if (dt < 1.0f / LOOP_HZ) continue;
    last = now;
    readImu();
    qIntegrate(gyr, dt);
    float tx, ty, tilt;
    tiltXY(tx, ty, tilt);
    static uint32_t pr = 0;
    if (mode == 'g') {
      for (int k = 0; k < 2; k++) {
        integ[k] = constrain(integ[k] + (k ? ty : tx) * dt, -I_LIMIT_DEG / KI, I_LIMIT_DEG / KI);
        float r = gyr[k] * RAD_TO_DEG;
        cmd[k] = KP * (k ? ty : tx) + KI * integ[k] + KD * r;
      }
      writeServos(cmd[0], cmd[1]);
    }
    if ((mode == 't' || mode == 'g') && millis() - pr > 100) {
      pr = millis();
      Serial.printf("tx %+6.2f  ty %+6.2f  tilt %5.2f  |  gyro %+6.1f %+6.1f %+6.1f deg/s  |  cmd %+5.2f %+5.2f\n", tx, ty, tilt,
                    gyr[0] * RAD_TO_DEG, gyr[1] * RAD_TO_DEG, gyr[2] * RAD_TO_DEG, cmd[0], cmd[1]);
    }
  }
}

// ----------------------------------------------------------------------------- setup
void setup() {
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  analogReadResolution(10);
  Serial.begin(115200);
  servoA.attach(PIN_SERVO_A); servoB.attach(PIN_SERVO_B); servoD.attach(PIN_SERVO_DEPLOY);
  servoD.writeMicroseconds(DEPLOY_HOLD_US);
  writeServos(0, 0);

  Wire.begin();
  Wire.setClock(I2C_CLOCK);
  bool imu_ok = imu.begin(Wire);
  baro_ok = baro.begin_I2C(BMP390_ADDR, &Wire);
  if (baro_ok) {
    baro.setTemperatureOversampling(BMP3_OVERSAMPLING_2X);
    baro.setPressureOversampling(BMP3_OVERSAMPLING_8X);
    baro.setIIRFilterCoeff(BMP3_IIR_FILTER_COEFF_3);
    baro.setOutputDataRate(BMP3_ODR_50_HZ);
  }
  sd_ok = SD.begin(BUILTIN_SDCARD);
  if (sd_ok) {
    char name[16];
    for (int i = 0; i < 1000; i++) {
      snprintf(name, sizeof(name), "FLT%03d.CSV", i);
      if (!SD.exists(name)) break;
    }
    flog = SD.open(name, FILE_WRITE);
    sd_ok = (bool)flog;
    if (sd_ok) flog.println("t_s,state,qw,qx,qy,qz,gx,gy,gz,ax_g,ay_g,az_g,tilt_x,tilt_y,tilt,cmd_x,cmd_y,alt_m,vbat,dt");
  }

  uint32_t t0 = millis();
  while (millis() - t0 < 3000) {             // 3 s window to enter bench mode
    if (Serial && Serial.available()) { while (Serial.available()) Serial.read(); bench(); }
    delay(10);
  }
  Serial.printf("IMU %s (acc 0x%02X, gyro 0x%02X), baro %s, SD %s, battery %.2f V\n", imu_ok ? "ok" : "FAIL", imu.acc_addr,
                imu.gyr_addr, baro_ok ? "ok" : "FAIL", sd_ok ? "ok" : "FAIL", vbat());
  // refuse to arm on any fault: long tone, repeat forever
  if (!imu_ok || !baro_ok || vbat() < VBAT_LOW) {
    while (true) { digitalWrite(PIN_BUZZER, HIGH); delay(1500); digitalWrite(PIN_BUZZER, LOW); delay(500); }
  }
  beep(1, 300);
  calibrateGyro();                           // rocket must be on the pad, still, while this runs (2 s)
  state = PAD;
  beep(3);                                   // 3 beeps = armed and waiting for launch
  t_last_us = micros();
}

// ----------------------------------------------------------------------------- loop
void loop() {
  uint32_t now = micros();
  float dt = (now - t_last_us) * 1e-6f;
  float period = (state == PAD) ? 1.0f / 200 : 1.0f / LOOP_HZ;
  if (dt < period) return;
  t_last_us = now;

  readImu();
  readBaro();
  float t = t_launch_us ? (now - t_launch_us) * 1e-6f : 0.0f;

  if (state == PAD) {
    if (acc_g[2] > LAUNCH_G) {
      qIntegrate(gyr, dt);                    // possible lift-off: stop re-levelling, start integrating
    } else {
      for (int k = 0; k < 3; k++) gbias[k] += 0.001f * gyr[k];   // slowly track gyro bias while still
      qFromGravity();
    }
    if (acc_g[2] > LAUNCH_G) {
      if (!t_cond_ms) t_cond_ms = millis();
      if (millis() - t_cond_ms >= LAUNCH_MS) {
        state = POWERED;
        t_launch_us = now - LAUNCH_MS * 1000UL;
        t_cond_ms = 0;
        integ[0] = integ[1] = 0;
        if (sd_ok) flog.println("# LAUNCH");
      }
    } else t_cond_ms = 0;
  } else {
    qIntegrate(gyr, dt);
  }

  float tx, ty, tilt;
  tiltXY(tx, ty, tilt);

  if (state == POWERED) {
    float a = 1.0f - expf(-2.0f * PI * RATE_LPF_HZ * dt);
    for (int k = 0; k < 2; k++) {
      rate_f[k] += a * (gyr[k] - rate_f[k]);
      float e = k ? ty : tx;
      integ[k] = constrain(integ[k] + e * dt, -I_LIMIT_DEG / KI, I_LIMIT_DEG / KI);
      cmd[k] = KP * e + KI * integ[k] + KD * rate_f[k] * RAD_TO_DEG;
    }
    writeServos(cmd[0], cmd[1]);
    if (tilt > ABORT_TILT_DEG) {
      state = ABORT;
      cmd[0] = cmd[1] = 0; writeServos(0, 0);
      if (ABORT_DEPLOYS && t > DEPLOY_MIN_S) deploy("abort");
    } else if (t > MIN_BURN_S && acc_g[2] < BURNOUT_G) {
      if (!t_cond_ms) t_cond_ms = millis();
      if (millis() - t_cond_ms >= BURNOUT_MS) { state = COAST; t_burnout_us = now; t_cond_ms = 0; }
    } else t_cond_ms = 0;
    if (t > BURN_TIME_S + 3.0f && state == POWERED) { state = COAST; t_burnout_us = now; }
    if (state == COAST) { cmd[0] = cmd[1] = 0; writeServos(0, 0); if (sd_ok) flog.println("# BURNOUT"); }
  }

  if (state == COAST || state == ABORT) {
    alt_max = max(alt_max, alt);
    if (state == ABORT && ABORT_DEPLOYS && t > DEPLOY_MIN_S) deploy("abort");
    float tb = t_burnout_us ? (now - t_burnout_us) * 1e-6f : t;
    if (t > DEPLOY_MIN_S && (alt < alt_max - APOGEE_DROP_M || (t_burnout_us && tb > DEPLOY_AFTER_BURNOUT_S))) {
      deploy(alt < alt_max - APOGEE_DROP_M ? "apogee" : "timer");
      state = DESCENT;
      alt_still = alt; t_still_ms = millis();
    }
    if (state == ABORT && deployed) { state = DESCENT; alt_still = alt; t_still_ms = millis(); }
  }

  if (state == DESCENT) {
    if (fabsf(alt - alt_still) > 1.0f) { alt_still = alt; t_still_ms = millis(); }
    if (millis() - t_still_ms > LANDED_STILL_S * 1000) { state = LANDED; if (sd_ok) { flog.println("# LANDED"); flog.flush(); } }
  }

  // logging: every loop in flight, PAD_LOG_HZ on the pad, flush once a second
  static uint32_t last_log = 0, last_flush = 0;
  if (state != PAD || millis() - last_log >= 1000 / PAD_LOG_HZ) { logLine(dt, tx, ty, tilt); last_log = millis(); }
  if (sd_ok && millis() - last_flush > 1000) { flog.flush(); last_flush = millis(); }

  if (state == LANDED) {                      // recovery beeper: 2 beeps every 3 s, servos relaxed
    static uint32_t lb = 0;
    if (millis() - lb > 3000) { lb = millis(); servoA.detach(); servoB.detach(); beep(2); }
  }
  digitalWrite(PIN_LED, (millis() / (state == PAD ? 500 : 100)) % 2);
}
