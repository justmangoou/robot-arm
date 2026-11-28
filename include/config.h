// Everything you might want to tune: pins, joint limits, speeds and base settings.
#pragma once
#include <Arduino.h>
#include <arm-math.h>

/* ---- Pins (ESP32-C3 SuperMini) ----
 * Right header (top->bottom): 5V GND 3V3 | GPIO4 GPIO3 GPIO2 GPIO1 GPIO0
 * Left  header (top->bottom): GPIO5 GPIO6 GPIO7 GPIO8 GPIO9 GPIO10 GPIO20 GPIO21
 * Unused on purpose: GPIO2 (strapping), GPIO8 (strapping + LED), GPIO9 (strapping + BOOT button).
 * Serial is USB CDC (the USB-C port), so GPIO20/21 are free for the stepper.
 * Servo pins are in the servo table below. GPIO4 is unused: it gave no output on this board.
 */
constexpr uint8_t PUMP_PIN = 5;     // pump + 3/2 valve, one HW-517 PWM input
constexpr uint8_t I2C_SDA_PIN = 6;  // AS5600
constexpr uint8_t I2C_SCL_PIN = 7;
constexpr uint8_t STEPPER_STEP_PIN = 20;  // TMC2208
constexpr uint8_t STEPPER_DIR_PIN = 21;

// ---- Servo joints ----
struct ServoConfig {
  const char *name;
  uint8_t pin;
  float minDeg, maxDeg;   // software limits
  uint16_t minUs, maxUs;  // pulse width at 0 and 180 deg
  float homeDeg;          // target of the H command
  float speed;            // deg/s
};

constexpr int NUM_SERVOS = 4;
// Columns are aligned by hand, so the formatter skips this table.
// clang-format off
constexpr ServoConfig kServoCfg[NUM_SERVOS] = {
  //  name       pin   min     max     minUs maxUs  home    speed
  {"shoulder",   10,   33.1f,  116.4f,  500,  2500,  90.0f,  20.0f},  // S0, J2: 20kg
  {"elbow",       3,    7.0f,  170.0f,  500,  2500,  90.0f,  30.0f},  // S1: MG996R
  {"wrist",       1,    0.0f,   90.0f,  500,  2500,  45.0f,  40.0f},  // S2: MG90S
  {"gripper",     0,    0.0f,  180.0f,  500,  2500, 130.0f,  40.0f},  // S3: MG90S
};
// clang-format on

// Gap between waking servos, so their first full-speed moves never draw current together.
constexpr uint32_t kServoWakeGapMs = 700;

// ---- Base motor: NEMA17 + TMC2208 ----
constexpr float kMotorStepsPerRev = 200.0f;  // 1.8 deg motor
constexpr float kMicrosteps = 8.0f;          // TMC2208 MS1 and MS2 to GND
constexpr float kGearRatio = 1.0f;           // motor turns per base turn
constexpr float kStepsPerDeg = armmath::stepsPerDeg(kMotorStepsPerRev, kMicrosteps, kGearRatio);
constexpr float kBaseMaxSpeed = 75.0f * kStepsPerDeg;  // steps/s
constexpr float kBaseAccel = 225.0f * kStepsPerDeg;    // steps/s^2

// Kept inside +/-180 so the single-turn encoder reading never wraps and cables cannot wind up.
constexpr float kBaseMinDeg = -170.0f;
constexpr float kBaseMaxDeg = 170.0f;

// ---- Base closed loop (AS5600 on the base output shaft) ----
constexpr float kPositionTolDeg = 0.5f;   // close enough to the target
constexpr int kMaxCorrections = 3;        // extra moves allowed to reach it
constexpr float kFollowErrorDeg = 10.0f;  // motor and encoder disagree this much -> fault
constexpr uint32_t kEncoderCheckMs = 50;  // how often to check while moving
constexpr uint32_t kSettleMs = 150;       // wait after a move before measuring
constexpr float kCalibrationDeg = 15.0f;  // test move made by CAL
