# Real-Time Pitch Control on a Dual-Motor UAV (Bi-Copter)

A single-axis attitude-control testbed in which an Arduino UNO stabilises the
pitch of a dual-motor (bi-copter) arm by **differential thrust**. The pitch angle
is measured with an MPU6050 inertial sensor and two brushless motors are driven
through electronic speed controllers (ESCs) to hold a commanded attitude. The
work was developed for a Control Systems course and is used as a hardware
platform for studying real-time feedback control.

The repository provides two control implementations on identical hardware:

- **Version 1** — a classical single-loop PID acting on the pitch angle.
- **Version 2** — a cascaded angle/rate controller with derivative-on-measurement,
  filtering and anti-windup, ported from the author's full tilt-rotor bi-copter
  flight controller and reduced to the single actuated axis of this rig.

> **Scope.** This is a one-degree-of-freedom (pitch-only) rig mounted on a pivot,
> not a free-flying aircraft. It isolates one axis so that the controller can be
> studied and tuned safely.

---

## Contents

- [1. Hardware and components](#1-hardware-and-components)
- [2. Control principle](#2-control-principle)
- [3. Version 1 — single-loop PID (current baseline)](#3-version-1--single-loop-pid-current-baseline)
- [4. Version 2 — cascaded angle/rate controller](#4-version-2--cascaded-anglerate-controller)
- [5. Comparison of the two versions](#5-comparison-of-the-two-versions)
- [6. Repository structure](#6-repository-structure)
- [7. Build and operation](#7-build-and-operation)
- [8. Command reference](#8-command-reference)
- [9. Background and academic references](#9-background-and-academic-references)
- [10. Learning outcomes](#10-learning-outcomes)
- [11. Author and license](#11-author-and-license)

---

## 1. Hardware and components

The physical rig is **fixed across both versions**; only the firmware and control
design change. This allows the two controllers to be compared directly on the
same plant.

| Component       | Specification / model                     | Role                                             |
|-----------------|-------------------------------------------|--------------------------------------------------|
| Microcontroller | Arduino UNO (ATmega328P, 8-bit, 16 MHz)   | Reads the sensor, runs the control loop, drives ESCs |
| Inertial sensor | GY-87 board with MPU6050 (3-axis gyro + accelerometer) | Provides pitch angle (via DMP) and pitch rate (gyro) |
| Motors          | 2 × brushless DC, **1400 KV**             | Produce thrust for balancing                     |
| Propellers      | 2 × **10 inch**                           | Convert motor thrust into lift                   |
| ESCs            | 2 × electronic speed controllers          | Convert a 1000–2000 µs PWM pulse into motor power |
| Command input   | Analog joystick and/or USB serial         | Sets the pitch setpoint; engages/disengages control |
| Power           | LiPo battery sized for the motor/ESC pair | Supplies the motors                              |

**Signal connections**

| Signal                | Arduino pin |
|-----------------------|-------------|
| Left motor (ESC)      | D9          |
| Right motor (ESC)     | D10         |
| IMU (I²C SDA / SCL)    | A4 / A5     |
| Joystick VRx (setpoint) | A1        |
| Joystick button (SW)  | D4          |

ESC pulse convention used throughout: `1000 µs` = disarmed/stop, `~1120 µs` =
idle/bias point for balancing, `1700 µs` = upper limit imposed in firmware.

---

## 2. Control principle

Pitch is controlled by **differential thrust**: the controller computes a
correction `u` and applies it antisymmetrically to the two motors,

```
left motor  = base + u
right motor = base - u
```

so that one motor speeds up while the other slows down, producing a restoring
torque about the pitch pivot. The control law that produces `u` is what differs
between Version 1 and Version 2.

```
   setpoint          error            control law            differential
   (desired  ──►  Σ  ─────►  [ Version 1: PID(angle)  ]  ──►  mixing   ──► motors
    pitch)        ▲          [ Version 2: angle→rate  ]        L=base+u
                  │                       cascade    ]         R=base-u
                  │ measured pitch (MPU6050)
                  └──────────────────────────────────────────────────────
```

---

## 3. Version 1 — single-loop PID (current baseline)

**Status: implemented.** Files: `Arduino code/testing PID bicopter.ino` (serial
control) and `Arduino code/JOY_PITCH_PID.ino` (joystick control).

Version 1 is a textbook **positional PID controller acting directly on the pitch
angle**:

```
u = Kp·e + Ki·∫e·dt + Kd·de/dt,     e = setpoint − pitch
```

- Pitch angle is obtained from the MPU6050's on-chip Digital Motion Processor
  (DMP), which fuses gyro and accelerometer data.
- Gains in the current build: `Kp = 3.0`, `Ki = 0.0`, `Kd = 1.5–2.0`; with
  `Ki = 0` the controller operates as proportional–derivative in practice.
- The output is applied through the differential-thrust mixer and clamped with
  `constrain()`.
- Two front-ends share the same core loop: setpoint and start/stop over the
  serial monitor, or setpoint from the joystick with the button toggling control.

**Limitations.** These motivate Version 2:

1. The derivative is taken on the **error**, so a step change in setpoint causes a
   large transient ("derivative kick"), and unfiltered gyro noise is amplified.
2. There is **no anti-windup**; a non-zero `Ki` would integrate without bound
   during saturation.
3. The loop executes **whenever a DMP packet is available**, so the effective
   sample time is irregular and the computed `de/dt` is noisy.
4. Control is **single-loop on angle only**; there is no explicit inner rate loop.

---

## 4. Version 2 — cascaded angle/rate controller

**Status: implemented.** File: `Arduino code/V2_CASCADED_PITCH.ino`.

Version 2 rebuilds the control law around the mechanism used in the author's
full tilt-rotor bi-copter flight controller, *Attitude Control of a Tilt-Rotor
Bicopter on an ESP32-S3* (see
[references](#9-background-and-academic-references)), reduced to the single axis
this rig actuates. The flight controller stabilises roll by differential thrust
with a cascaded angle/rate PID; Version 2 applies that same structure to the
pitch axis of this two-motor rig.

**Control structure.** Two loops in series:

```
 outer ANGLE loop                         inner RATE loop (PID)
 ────────────────                         ─────────────────────
 r* = Kθ · (θ* − θ)      ───►      u = Kp·(r* − ω) + Ki·∫(r* − ω)dt − Kd·ω̇
 (angle error → rate demand)              (drive the gyro rate ω to the demand r*)
```

where `θ` is the measured pitch angle, `θ*` the setpoint, `r*` the demanded pitch
rate (clamped), and `ω` the measured pitch rate from the gyro.

**Features ported from the flight controller:**

1. **Cascaded loops.** An outer proportional angle loop produces a rate demand;
   an inner rate PID drives the measured gyro rate to that demand. This is the
   standard multirotor attitude architecture and gives more direct damping than a
   single angle loop.
2. **Derivative on the measurement.** The D term acts on the (filtered) gyro
   rate, not on the error, eliminating derivative kick on setpoint changes.
3. **First-order (PT1) low-pass filtering** of both the rate measurement and the
   derivative term, so sensor noise is not fed to the motors.
4. **Conditional-integration anti-windup.** The integrator stops accumulating
   while the output is already saturated in the same direction, and is held off
   briefly after control is engaged (the analogue of the flight controller's
   take-off latch that prevents ground wind-up).
5. **Fixed-rate loop.** The controller runs on a constant tick (`LOOP_HZ`, 100 Hz
   by default) with a true `dt`, decoupled from DMP packet timing.
6. **Saturation-aware differential mixing.** When a motor command reaches its
   limit, both motors are shifted together so the pitch difference — the control
   authority — is preserved, following the mixing rule in the flight controller.
7. **Safety.** Motors are commanded OFF before anything else in `setup()`, and
   the controller auto-disarms if the rig tips past a tilt limit.

The joystick front-end from Version 1 is retained: the stick sets the pitch
setpoint and the button toggles balancing.

> Gains in Version 2 (`ANGLE_P`, `RATE_KP`, `RATE_KI`, `RATE_KD`, filter cutoffs)
> are documented starting points and must be tuned on the rig. Tune with the
> propellers removed first, then increase authority gradually.

---

## 5. Comparison of the two versions

| Aspect              | Version 1                              | Version 2                                                  |
|---------------------|----------------------------------------|------------------------------------------------------------|
| Control structure   | Single PID on pitch angle              | Cascaded outer angle loop + inner rate PID                 |
| Derivative term     | On the error (kick-prone)              | On the measurement (gyro rate), PT1-filtered               |
| Measurement filtering | None                                 | PT1 low-pass on rate and on the derivative                 |
| Integral term       | `Ki = 0`, no anti-windup               | Conditional-integration anti-windup + engage latch         |
| Loop timing         | Runs on DMP packet availability        | Fixed-rate loop with a true `dt`                           |
| Mixing saturation   | Independent `constrain()` per motor    | Shifts both motors to preserve the pitch difference        |
| Safety              | Manual stop command                    | Motors-off-first, tilt-limit auto-stop                     |
| Command interface   | Serial and joystick                    | Joystick (serial telemetry out)                            |

Both versions run on the **same hardware**, so the step response, disturbance
rejection and noise behaviour of the two control laws can be compared directly.

---

## 6. Repository structure

```
Real-Time-Pitch-Control-on-Dual-Motor-UAV/
├── Arduino code/
│   ├── testing PID bicopter.ino   # V1 — serial-controlled single-loop PID
│   ├── JOY_PITCH_PID.ino          # V1 — joystick-controlled single-loop PID
│   └── V2_CASCADED_PITCH.ino      # V2 — cascaded angle/rate controller
└── README.md
```

**Library dependencies (Arduino):** `Wire`, `I2Cdev`, `MPU6050`
(`MPU6050_6Axis_MotionApps20`), `Servo`. The I2Cdev and MPU6050 DMP libraries are
from the `i2cdevlib` project.

---

## 7. Build and operation

1. Install the libraries listed above (the I2Cdev + MPU6050 DMP libraries from
   `i2cdevlib`).
2. Wire the IMU over I²C (A4/A5) and the two ESC signal lines to D9 and D10.
3. Open the chosen sketch, select **Arduino UNO**, and upload.
4. Open the serial monitor at **115200 baud**.
5. Wait for the `ESCs armed` message, engage control (joystick button, or `b` in
   the V1 serial sketch), and tune the gains.

> **Safety.** Bench-test with the propellers removed first, keep clear of the
> rotor plane, and keep the stop command (joystick button / `x`) within reach.
> In Version 2, note the pitch-axis gyro mapping: `readPitchRateDps()` reads the
> Y gyro axis, which suits the common GY-87 mounting; change the axis if the
> board is mounted differently, and flip `PITCH_SIGN` if the rig corrects the
> wrong way.

---

## 8. Command reference

**Version 1 — serial sketch (`testing PID bicopter.ino`)**

| Command | Function                                   |
|---------|--------------------------------------------|
| `b`     | Begin PID balancing                        |
| `s`     | Reset pitch setpoint to 0°                 |
| `r`     | Increase setpoint by +10° (tilt forward)   |
| `l`     | Decrease setpoint by −10° (tilt backward)  |
| `x`     | Stop balancing (ESC output → 1000 µs)      |
| `z`     | Safety reset: zero setpoint, balance off   |

**Versions 1 and 2 — joystick (`JOY_PITCH_PID.ino`, `V2_CASCADED_PITCH.ino`)**

| Input            | Function                                            |
|------------------|-----------------------------------------------------|
| Button (SW, D4)  | Toggle balancing on/off                            |
| Stick X (A1)     | Set the live pitch setpoint (± up to ~50°, deadzoned) |

---

## 9. Background and academic references

**Control method.** Version 1 is a classical single-loop **PID** on an attitude
angle; Version 2 is a **cascaded angle/rate PID** with derivative-on-measurement,
low-pass filtering and anti-windup — the attitude-control structure used in
production multirotor flight controllers. Both actuate the plant through
**differential-thrust mixing**.

**Companion project (origin of the Version 2 mechanism)**

- M. Abdelsabour, *Attitude Control of a Tilt-Rotor Bicopter on an ESP32-S3*,
  2026. Flight-controller firmware whose cascaded angle/rate loops,
  derivative-on-measurement rate PID, PT1 filtering, anti-windup and
  saturation-preserving mixer are the basis of Version 2 here.
  https://github.com/mohammedabdelsaboor/BI-Copter-Flight-controller

**Control theory**

- K. J. Åström and R. M. Murray, *Feedback Systems: An Introduction for
  Scientists and Engineers*, Princeton University Press, 2008. Open access:
  https://fbswiki.org/ — PID control, stability and loop shaping.
- K. J. Åström and T. Hägglund, *PID Controllers: Theory, Design, and Tuning*,
  2nd ed., ISA, 1995. Reference on PID tuning, anti-windup and derivative
  filtering, as used in Version 2.
- B. Beauregard, *Improving the Beginner's PID* series, 2011 —
  derivative-on-measurement, anti-windup and fixed sample time for embedded PID;
  basis of the Arduino `PID_v1` library.
  http://brettbeauregard.com/blog/2011/04/improving-the-beginners-pid-introduction/

**UAV / multirotor attitude control**

- S. Bouabdallah, A. Noth and R. Siegwart, "PID vs LQ Control Techniques Applied
  to an Indoor Micro Quadrotor," *IEEE/RSJ IROS*, 2004.
- G. M. Hoffmann, H. Huang, S. L. Waslander and C. J. Tomlin, "Quadrotor
  Helicopter Flight Dynamics and Control: Theory and Experiment," *AIAA GNC
  Conference*, 2007.
- R. Mahony, V. Kumar and P. Corke, "Multirotor Aerial Vehicles: Modeling,
  Estimation, and Control of Quadrotor," *IEEE Robotics & Automation Magazine*,
  vol. 19, no. 3, 2012.
- Y. Qin, W. Xu, A. Lee and F. Zhang, "Gemini: A Compact yet Efficient Bi-Copter
  UAV for Indoor Applications," *IEEE Robotics and Automation Letters*, vol. 5,
  no. 2, 2020.

**Open-source references**

- `jrowberg/i2cdevlib` — MPU6050 + DMP driver used here:
  https://github.com/jrowberg/i2cdevlib
- `br3ttb/Arduino-PID-Library` — reference PID with anti-windup and fixed sample
  time: https://github.com/br3ttb/Arduino-PID-Library
- `ArduPilot` — production attitude control, cascaded PID and vectored-thrust
  mixing (the `sqrt_controller` and `MOT_THST_EXPO` ideas used in the companion
  flight controller): https://github.com/ArduPilot/ardupilot

---

## 10. Learning outcomes

- Design and implementation of classical **PID** and **cascaded angle/rate**
  attitude controllers on real hardware.
- Practical treatment of **derivative kick, measurement noise, integrator
  wind-up** and **actuator saturation**.
- Real-time **sensor → controller → actuator** interfacing (I²C IMU, PWM ESCs).
- Embedded controller **tuning, debugging and safety** practice.

---

## 11. Author and license

**Mohamed Abdelsabour Radwan** — Mechatronics Engineering, E-JUST.
GitHub: [@mohammedabdelsaboor](https://github.com/mohammedabdelsaboor) ·
LinkedIn: [profile](https://www.linkedin.com/in/mohammed-a-1b519321a/)

Open-source, intended for educational and experimental use.
