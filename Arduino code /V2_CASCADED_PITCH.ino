#include "Wire.h"
#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"
#include <Servo.h>

const float    LOOP_HZ = 100.0f;
const uint32_t LOOP_US = (uint32_t)(1000000.0f / LOOP_HZ);

const int ESC_OFF  = 1000;
const int ESC_BASE = 1120;
const int ESC_MAX  = 1700;

const float PITCH_SIGN = 1.0f;

const float ANGLE_P      = 6.0f;
const float MAX_RATE_DPS = 120.0f;

const float RATE_KP        = 1.2f;
const float RATE_KI        = 4.0f;
const float RATE_KD        = 0.020f;
const float RATE_I_LIMIT   = 180.0f;
const float RATE_OUT_LIMIT = 400.0f;

const float GYRO_FILTER_HZ = 40.0f;
const float D_FILTER_HZ    = 30.0f;

const float    CRASH_TILT_DEG = 45.0f;
const uint32_t I_ENABLE_MS    = 800;

const int   VRX_PIN           = A1;
const int   SW_PIN            = 4;
const int   JOY_CENTER        = 512;
const int   JOY_DEADZONE      = 30;
const float MAX_JOY_ANGLE_DEG = 50.0f;

MPU6050 mpu;
Servo   motorLeft;
Servo   motorRight;

bool        dmpReady = false;
uint8_t     fifoBuffer[64];
Quaternion  q;
VectorFloat gravity;
float       ypr[3];

bool     balanceActive = false;
uint32_t engageTimeMs  = 0;
bool     lastSwState   = HIGH;

uint32_t lastLoopUs = 0;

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

Pt1 gyroFilter;
Pt1 dFilter;

float pidI     = 0.0f;
float lastRate = 0.0f;
bool  pidFirst = true;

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

float readPitchRateDps() {
  return (float)mpu.getRotationY() / 131.0f;
}

void writeMotors(float output) {
  float left  = ESC_BASE + output;
  float right = ESC_BASE - output;

  const float high = max(left, right);
  if (high > ESC_MAX) { left -= (high - ESC_MAX); right -= (high - ESC_MAX); }
  const float low = min(left, right);
  if (low < ESC_OFF) { left += (ESC_OFF - low); right += (ESC_OFF - low); }

  motorLeft.writeMicroseconds((int)left);
  motorRight.writeMicroseconds((int)right);
}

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

  motorsOff();
  delay(500);
  motorLeft.writeMicroseconds(ESC_BASE);
  motorRight.writeMicroseconds(ESC_BASE);
  delay(3000);

  lastLoopUs = micros();
  Serial.println(F("ESCs armed. Press the joystick button (SW) to toggle balance."));
}

void loop() {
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
    delay(200);
  }
  lastSwState = swState;

  if (dmpReady && mpu.dmpGetCurrentFIFOPacket(fifoBuffer)) {
    mpu.dmpGetQuaternion(&q, fifoBuffer);
    mpu.dmpGetGravity(&gravity, &q);
    mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);
  }

  uint32_t now = micros();
  if ((uint32_t)(now - lastLoopUs) < LOOP_US) {
    return;
  }
  const float dt = (now - lastLoopUs) / 1000000.0f;
  lastLoopUs = now;

  const float pitch = PITCH_SIGN * ypr[1] * 180.0f / PI;

  int   joyX = analogRead(VRX_PIN);
  float setpoint = 0.0f;
  if (abs(joyX - JOY_CENTER) > JOY_DEADZONE) {
    setpoint = ((float)joyX - JOY_CENTER) * (MAX_JOY_ANGLE_DEG / JOY_CENTER);
  }

  if (!balanceActive) {
    return;
  }

  if (fabs(pitch) > CRASH_TILT_DEG) {
    balanceActive = false;
    motorsOff();
    Serial.println(F("CRASH - tilt limit, motors off"));
    return;
  }

  const float angleError = setpoint - pitch;
  const float rateSet    = clampf(ANGLE_P * angleError, MAX_RATE_DPS);

  const float rate      = gyroFilter.apply(PITCH_SIGN * readPitchRateDps());
  const float rateError = rateSet - rate;

  const float pTerm = RATE_KP * rateError;

  const bool  iEnabled = (millis() - engageTimeMs) > I_ENABLE_MS;
  const float outSoFar = pTerm + pidI;
  const bool  satHigh = (outSoFar >= RATE_OUT_LIMIT) && (rateError > 0.0f);
  const bool  satLow  = (outSoFar <= -RATE_OUT_LIMIT) && (rateError < 0.0f);
  if (iEnabled && !satHigh && !satLow) {
    pidI = clampf(pidI + RATE_KI * rateError * dt, RATE_I_LIMIT);
  } else if (!iEnabled) {
    pidI = 0.0f;
  }

  if (pidFirst || dt <= 0.0f) { lastRate = rate; pidFirst = false; }
  const float dRaw = (rate - lastRate) / dt;
  lastRate = rate;
  const float dTerm = -RATE_KD * dFilter.apply(dRaw);

  const float output = clampf(pTerm + pidI + dTerm, RATE_OUT_LIMIT);

  writeMotors(output);

  static uint8_t decim = 0;
  if (++decim >= 10) {
    decim = 0;
    Serial.print(F("Pitch:"));    Serial.print(pitch, 1);
    Serial.print(F(" Set:"));     Serial.print(setpoint, 1);
    Serial.print(F(" rateSet:")); Serial.print(rateSet, 1);
    Serial.print(F(" rate:"));    Serial.print(rate, 1);
    Serial.print(F(" out:"));     Serial.println(output, 1);
  }
}
