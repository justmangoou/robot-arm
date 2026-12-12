// ============================================================================================
//  ROBOT ARM SETTINGS: everything you might want to tune is in this one file.
// ============================================================================================
//
//  Most of these are only DEFAULTS. The values marked [console] can be changed while the arm
//  is running, from the app or the serial console, and are then saved in flash; the saved
//  value wins over this file. You only need to edit this file (and re-upload) for the rest.
//
//    What                         Console command        Saved
//    ---------------------------  ---------------------  -----
//    servo limits                 LIM n min max          yes
//    home / reach pose            SETHOME, SETREACH      yes
//                                 SETHOME n deg
//    servo deadband help          DB [n] d               yes
//    base speed                   BSPEED deg/s           yes
//    base step scale              BFIX, BSCALE           yes
//    base zero                    Z                      yes
//    base angle (open loop)       remembered by itself   yes
//    slower while carrying        section 5 below        no
//
//  To go back to this file's values for a saved setting, set it again with its command.
//  Lengths of the arm and the gripper (for the simulation and IK) are set in the PC app,
//  not here: "Chiều dài đầu hút (L4)".
// ============================================================================================
#pragma once
#include <Arduino.h>
#include <arm-math.h>

// --------------------------------------------------------------------------------------------
// 1. PINS (ESP32-C3 SuperMini)
// --------------------------------------------------------------------------------------------
//  Right header (top->bottom): 5V GND 3V3 | GPIO4 GPIO3 GPIO2 GPIO1 GPIO0
//  Left  header (top->bottom): GPIO5 GPIO6 GPIO7 GPIO8 GPIO9 GPIO10 GPIO20 GPIO21
//  Do not use: GPIO2 (strapping), GPIO8 (strapping + LED), GPIO9 (strapping + BOOT button),
//              GPIO4 (gave no output on this board). GPIO6/7 are free (AS5600 removed).
//  Serial is USB CDC (the USB-C port), so GPIO20/21 are free for the stepper.
//  Servo pins are in the servo table (section 2).
constexpr uint8_t PUMP_PIN = 5;           // pump + 3/2 valve, one HW-517 PWM input
constexpr uint8_t STEPPER_STEP_PIN = 20;  // TMC2208
constexpr uint8_t STEPPER_DIR_PIN = 21;

// --------------------------------------------------------------------------------------------
// 2. SERVOS (S0..S3)
// --------------------------------------------------------------------------------------------
//  min / max  software limits in deg (0..180)                       [console: LIM]
//  minUs/maxUs pulse width at 0 and 180 deg (servo datasheet, usually 500 / 2500)
//  home       angle of the H command: arm straight up, tool square [console: SETHOME]
//  speed      top speed, deg/s           accel  deg/s^2: how softly moves start and stop
//  Shoulder and elbow have ~5 deg of mechanical play. Software compensation was tried and
//  removed: it shifted every position, including home, away from what was set by eye.
struct ServoConfig {
  const char *name;
  uint8_t pin;
  float minDeg, maxDeg;
  uint16_t minUs, maxUs;
  float homeDeg;
  float speed;
  float accel;
};

constexpr int NUM_SERVOS = 4;
// clang-format off
constexpr ServoConfig kServoCfg[NUM_SERVOS] = {
  //  name        pin  min     max      minUs maxUs  home     speed   accel
  {"shoulder",    0,   45.6f,  180.0f,  500,  2500, 135.6f,  60.0f, 120.0f},  // S0, J2: 20 kg servo
  {"elbow",       1,    7.0f,  170.0f,  500,  2500,  87.5f,  80.0f, 160.0f},  // S1, J3: MG996R
  {"wrist",       3,    0.0f,   90.0f,  500,  2500,  45.5f,  90.0f, 150.0f},  // S2, J4: MG90S
  {"gripper",    10,    0.0f,  180.0f,  500,  2500, 165.0f,  60.0f, 150.0f},  // S3, J5: MG90S 360
  //  S3 is a 360 deg servo (section 3): only its name and pin are used.
};
// clang-format on

// Servos are woken one at a time, this far apart, so their first moves never draw current
// together (brown-out reset).
constexpr uint32_t kServoWakeGapMs = 700;

// --------------------------------------------------------------------------------------------
// 3. J5 GRIPPER ROTATION: 360 deg (continuous) MG90S
// --------------------------------------------------------------------------------------------
//  The pulse sets speed and direction, not an angle, so J5 never takes angle commands
//  (S3, J, JS, H, REACH leave it alone). Only "R <speed %>" turns it (-100..100, 0 = stop).
//  Stop = no pulses at all, so it stands still whatever its trim. It also stops by itself if
//  no new R command comes for kSpinTimeoutMs (button released, cable pulled, app closed).
//  The app's LB/RB speed is set in tools/armapp/main_window.py: PAD_SPIN and PAD_SLOW["j5"].
constexpr int kSpinServo = 3;
constexpr float kSpinStopUs = 1500.0f;  // pulse width where the servo stands still
constexpr float kSpinSpanUs = 500.0f;   // pulse change at 100 % (1000..2000 us)
constexpr uint32_t kSpinTimeoutMs = 400;

// --------------------------------------------------------------------------------------------
// 4. BASE MOTOR: NEMA17 + TMC2208
// --------------------------------------------------------------------------------------------
constexpr float kMotorStepsPerRev = 200.0f;  // 1.8 deg motor
constexpr float kMicrosteps = 8.0f;          // TMC2208 MS1 and MS2 to GND
constexpr float kGearRatio = 5.0f;           // motor turns per base turn: 20T pulley -> 100T
constexpr float kStepsPerDeg = armmath::stepsPerDeg(kMotorStepsPerRev, kMicrosteps, kGearRatio);

constexpr float kBaseDefaultSpeed = 120.0f;  // deg/s                         [console: BSPEED]
constexpr float kBaseMinSpeed = 10.0f;       // range BSPEED accepts
constexpr float kBaseMaxSpeed = 360.0f;
constexpr float kBaseAccelFactor = 6.0f;     // full speed in 1/6 s, and stops as fast

// Kept inside +/-175 so the cables cannot wind up.
constexpr float kBaseMinDeg = -175.0f;
constexpr float kBaseMaxDeg = 175.0f;

// --------------------------------------------------------------------------------------------
// 5. CARRYING: slower while the suction is on (U1), so a held part does not swing or drop
// --------------------------------------------------------------------------------------------
//  Share of the normal speed (1.0 = no change). Acceleration is scaled the same way.
//  Back to full speed as soon as the suction is off (U0).
//  The PC app slows its gamepad and auto-run moves by the same amounts (CARRY_* in
//  tools/armapp/main_window.py): keep the two in step.
constexpr float kCarryBaseSpeed = 0.5f;   // base: half speed
constexpr float kCarryServoSpeed = 0.9f;  // shoulder, elbow, wrist: 10 % slower
