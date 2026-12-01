/**
 * V2_CASCADED_PITCH.ino
 *
 * Version 2 of the dual-motor (bi-copter) pitch controller.
 *
 * V1 used a single positional PID acting directly on the pitch ANGLE, with the
 * derivative taken on the error and no anti-windup. V2 rebuilds the control law
 * around the mechanism used in the author's full tilt-rotor bi-copter flight
 * controller (bi_copter_firmware), reduced to the one axis this rig actuates
 * (pitch, by differential thrust on the two BLDC motors):
 *
 *   1. Cascaded loops. An outer ANGLE loop turns the angle error into a desired
 *      pitch RATE; an inner RATE PID drives the motors so the measured gyro rate
 *      follows that demand. This is the standard multirotor attitude structure.
 *   2. Derivative on the measurement (gyro rate), low-pass filtered (PT1), so a
 *      fast setpoint change does not cause a derivative "kick" and gyro noise is
 *      not amplified.
 *   3. Conditional-integration anti-windup: the integrator stops accumulating
 *      while the motor output is already saturated in that direction.
 *   4. Fixed-rate loop (LOOP_HZ) with a real dt, instead of running whenever a
 *      DMP packet happens to arrive.
 *   5. Differential-thrust mixing that, when a motor hits its limit, shifts both
 *      motors together so the pitch difference (control authority) is preserved.
 *   6. Safety: motors are commanded OFF before anything else, the I term is only
 *      enabled a moment after balancing is engaged, and the controller auto-stops
 *      if the rig tips past a tilt limit.
 *
 * The joystick front-end from V1 is kept: the stick sets the pitch setpoint and
 * the stick button toggles balancing on/off.
 *
 * Hardware is unchanged from V1: Arduino UNO, GY-87 / MPU6050 (DMP), two BLDC
 * 1400 KV motors with 10" props on ESCs (pins 9 and 10), analog joystick.
 *
 * SAFETY: always bench-test with the propellers removed first.
 */

#include "Wire.h"
#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"
#include <Servo.h>

// ----------------------------- Configuration --------------------------------

// Loop rate. A fixed tick gives the PID a constant dt and predictable filtering.
const float    LOOP_HZ = 100.0f;
const uint32_t LOOP_US = (uint32_t)(1000000.0f / LOOP_HZ);

// ESC pulse range (microseconds).
const int ESC_OFF   = 1000;  // disarmed / stop
const int ESC_BASE  = 1120;  // idle / balancing bias point
const int ESC_MAX   = 1700;

// Pitch axis sign. If the rig corrects the wrong way, flip this to -1.
const float PITCH_SIGN = 1.0f;

// --- Outer ANGLE loop: angle error (deg) -> desired pitch rate (deg/s) ---
const float ANGLE_P        = 6.0f;    // proportional gain of the outer loop
const float MAX_RATE_DPS   = 120.0f;  // clamp on the demanded rate

// --- Inner RATE PID: rate error (deg/s) -> ESC offset (microseconds) ---
const float RATE_KP        = 1.2f;    // us per (deg/s)
const float RATE_KI        = 4.0f;    // us per (deg/s) per second
const float RATE_KD        = 0.020f;  // us per (deg/s/s)
const float RATE_I_LIMIT   = 180.0f;  // |I term| clamp, us
const float RATE_OUT_LIMIT = 400.0f;  // |total output| clamp, us

// Low-pass cutoffs (Hz). GYRO filters the measurement, D filters the derivative.
const float GYRO_FILTER_HZ = 40.0f;
const float D_FILTER_HZ    = 30.0f;

// Safety.
const float CRASH_TILT_DEG = 45.0f;   // auto-stop if |pitch| exceeds this
const uint32_t I_ENABLE_MS = 800;     // enable the I term this long after engage

// Joystick (same wiring as V1).
const int   VRX_PIN           = A1;
const int   SW_PIN            = 4;
const int   JOY_CENTER        = 512;
const int   JOY_DEADZONE      = 30;
const float MAX_JOY_ANGLE_DEG = 50.0f;

// ------------------------------- Globals ------------------------------------

MPU6050 mpu;
Servo   motorLeft;
Servo   motorRight;

bool     dmpReady = false;
uint8_t  fifoBuffer[64];
Quaternion  q;
VectorFloat gravity;
float    ypr[3];

bool     balanceActive = false;
uint32_t engageTimeMs  = 0;
bool     lastSwState   = HIGH;

uint32_t lastLoopUs = 0;

// Minimal first-order low-pass (PT1), the same form used in the flight firmware.
struct Pt1 {
  float gain  = 1.0f;
  float state = 0.0f;
  void configure(float cutoffHz, float sampleHz) {
    if (cutoffHz <= 0.0f || sampleHz <= 0.0f) { gain = 1.0f; return; }
    const float rc = 1.0f / (2.0f * PI * cutoffHz);
    const float dt = 1.0f / sampleHz;
    gain = dt / (rc + dt);
  }
  float apply(float in) { state += gain * (in - state); return state; }
  void reset() { state = 0.0f; }
};

Pt1 gyroFilter;   // on the measured pitch rate
Pt1 dFilter;      // on the derivative term

// Inner rate-PID state.
float pidI = 0.0f;
float lastRate = 0.0f;
bool  pidFirst = true;

// ------------------------------- Helpers ------------------------------------

float clampf(float v, float limit) {
  return (v > limit) ? limit : ((v < -limit) ? -limit : v);
}

void resetController() {
  pidI = 0.0f;
  lastRate = 0.0f;
  pidFirst = true;
  gyroFilter.reset();
  dFilter.reset();
}

void motorsOff() {
  motorLeft.writeMicroseconds(ESC_OFF);
  motorRight.writeMicroseconds(ESC_OFF);
}

// Read pitch rate (deg/s) from the raw gyro. MPU6050 at +-250 dps -> 131 LSB/(deg/s).
// ypr[1] (pitch) corresponds to the Y gyro axis in the common GY-87 mounting;
// change getRotationY to X/Z if your board is mounted differently.
float readPitchRateDps() {
  return (float)mpu.getRotationY() / 131.0f;
}

// Differential-thrust mixer. output is an ESC offset in microseconds.
// left = base + u, right = base - u; if a motor would exceed ESC_MAX or drop
// below ESC_OFF, both are shifted together so the pitch difference is kept.
void writeMotors(float output) {
  float left  = ESC_BASE + output;
  float right = ESC_BASE - output;

  const float high = max(left, right);
  if (high > ESC_MAX)  { left -= (high - ESC_MAX);  right -= (high - ESC_MAX); }
  const float low = min(left, right);
  if (low < ESC_OFF)   { left += (ESC_OFF - low);   right += (ESC_OFF - low); }

  motorLeft.writeMicroseconds((int)left);
  motorRight.writeMicroseconds((int)right);
}

// ------------------------------- Setup --------------------------------------

void setup() {
  Serial.begin(115200);
  Wire.begin();

  pinMode(SW_PIN, INPUT_PULLUP);

  mpu.initialize();
  if (mpu.dmpInitialize() == 0) {
    mpu.setDMPEnabled(true);
    dmpReady = true;
    Serial.println(F("MPU6050 ready."));
  } else {
    Serial.println(F("MPU6050 init failed."));
  }

  gyroFilter.configure(GYRO_FILTER_HZ, LOOP_HZ);
  dFilter.configure(D_FILTER_HZ, LOOP_HZ);

  motorLeft.attach(9);
  motorRight.attach(10);

  // Motors OFF first, then arm the ESCs at the base pulse.
  motorsOff();
  delay(500);
  motorLeft.writeMicroseconds(ESC_BASE);
  motorRight.writeMicroseconds(ESC_BASE);
  delay(3000);

  lastLoopUs = micros();
  Serial.println(F("ESCs armed. Press the joystick button (SW) to toggle balance."));
}

// -------------------------------- Loop --------------------------------------

void loop() {
  // --- Toggle balancing on the button edge ---
  int swState = digitalRead(SW_PIN);
  if (lastSwState == HIGH && swState == LOW) {
    balanceActive = !balanceActive;
    if (balanceActive) {
      resetController();
      engageTimeMs = millis();
      Serial.println(F("Balance ON"));
    } else {
      motorsOff();
      Serial.println(F("Balance OFF"));
    }
    delay(200);  // debounce
  }
  lastSwState = swState;

  // --- Keep the DMP FIFO drained so the angle stays current ---
  if (dmpReady && mpu.dmpGetCurrentFIFOPacket(fifoBuffer)) {
    mpu.dmpGetQuaternion(&q, fifoBuffer);
    mpu.dmpGetGravity(&gravity, &q);
    mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);
  }

  // --- Run the controller on a fixed tick ---
  uint32_t now = micros();
  if ((uint32_t)(now - lastLoopUs) < LOOP_US) {
    return;
  }
  const float dt = (now - lastLoopUs) / 1000000.0f;
  lastLoopUs = now;

  const float pitch = PITCH_SIGN * ypr[1] * 180.0f / PI;

  // Setpoint from the joystick (same mapping as V1).
  int   joyX = analogRead(VRX_PIN);
  float setpoint = 0.0f;
  if (abs(joyX - JOY_CENTER) > JOY_DEADZONE) {
    setpoint = ((float)joyX - JOY_CENTER) * (MAX_JOY_ANGLE_DEG / JOY_CENTER);
  }

  if (!balanceActive) {
    return;  // motors already OFF; nothing to do
  }

  // Safety: tip-over cutoff.
  if (fabs(pitch) > CRASH_TILT_DEG) {
    balanceActive = false;
    motorsOff();
    Serial.println(F("CRASH - tilt limit, motors off"));
    return;
  }

  // --- Outer ANGLE loop: angle error -> desired pitch rate ---
  const float angleError = setpoint - pitch;
  const float rateSet    = clampf(ANGLE_P * angleError, MAX_RATE_DPS);

  // --- Inner RATE PID (derivative on measurement, anti-windup) ---
  const float rate      = gyroFilter.apply(PITCH_SIGN * readPitchRateDps());
  const float rateError = rateSet - rate;

  const float pTerm = RATE_KP * rateError;

  // Conditional integration: do not wind up while saturated the same direction,
  // and hold the I term off briefly right after engaging.
  const bool iEnabled = (millis() - engageTimeMs) > I_ENABLE_MS;
  float outSoFar = pTerm + pidI;  // provisional, to test saturation
  const bool satHigh = (outSoFar >= RATE_OUT_LIMIT) && (rateError > 0.0f);
  const bool satLow  = (outSoFar <= -RATE_OUT_LIMIT) && (rateError < 0.0f);
  if (iEnabled && !satHigh && !satLow) {
    pidI = clampf(pidI + RATE_KI * rateError * dt, RATE_I_LIMIT);
  } else if (!iEnabled) {
    pidI = 0.0f;
  }

  // D on the measurement (negative sign): resists fast rate changes without kick.
  if (pidFirst || dt <= 0.0f) { lastRate = rate; pidFirst = false; }
  const float dRaw = (rate - lastRate) / dt;
  lastRate = rate;
  const float dTerm = -RATE_KD * dFilter.apply(dRaw);

  const float output = clampf(pTerm + pidI + dTerm, RATE_OUT_LIMIT);

  writeMotors(output);

  // --- Telemetry ---
  static uint8_t decim = 0;
  if (++decim >= 10) {  // ~10 Hz over serial
    decim = 0;
    Serial.print(F("Pitch:"));   Serial.print(pitch, 1);
    Serial.print(F(" Set:"));    Serial.print(setpoint, 1);
    Serial.print(F(" rateSet:")); Serial.print(rateSet, 1);
    Serial.print(F(" rate:"));   Serial.print(rate, 1);
    Serial.print(F(" out:"));    Serial.println(output, 1);
  }
}
