#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

/* ---- Pin map (ESP32-C3 SuperMini) ----
 * Right header (top->bottom): 5V GND 3V3 | GPIO4 GPIO3 GPIO2 GPIO1 GPIO0
 * Left  header (top->bottom): GPIO5 GPIO6 GPIO7 GPIO8 GPIO9 GPIO10 GPIO20 GPIO21
 * Unused on purpose: GPIO2 (strapping), GPIO8 (strapping + LED), GPIO9 (strapping + BOOT button).
 *
 * Servos   GPIO0 GPIO1 GPIO3 GPIO4   (right header, bottom to top; see kServoCfg)
 * AS5600   SDA GPIO6, SCL GPIO7      (board-labeled SDA/SCL)
 * Stepper  STEP GPIO20, DIR GPIO21, EN GPIO10 (EN active low, left header bottom)
 * Serial   USB CDC (the USB-C port), so GPIO20/21 UART is free
 */
constexpr int NUM_SERVOS = 4;

constexpr uint8_t STEPPER_STEP_PIN = 20;
constexpr uint8_t STEPPER_DIR_PIN  = 21;
constexpr uint8_t STEPPER_EN_PIN   = 10;

constexpr uint8_t I2C_SDA_PIN = 6;   // board-labeled SDA
constexpr uint8_t I2C_SCL_PIN = 7;   // board-labeled SCL

// ---- Servos: order is shoulder, elbow, wrist, gripper ----
struct ServoConfig {
  uint8_t pin;             // GPIO
  float minDeg, maxDeg;    // software limits
  uint16_t minUs, maxUs;   // pulse at 0 / 180 deg
};
constexpr ServoConfig kServoCfg[NUM_SERVOS] = {
  {0, 33.1f,   116.4f, 500, 2500},  // 0 shoulder
  {1, 0.0f,   180.0f, 500, 2500},  // 1 elbow
  {3, 0.0f,   90.0f,  500, 2500},  // 2 wrist
  {4, 0.0f,  180.0f, 500, 2500},  // 3 gripper
};
constexpr float kServoHomeDeg[NUM_SERVOS] = {90.0f, 90.0f, 45.0f, 130.0f};

// ---- Base stepper ----
constexpr float kStepsPerRev = 200.0f * 16.0f;  // 1.8 deg motor, 1/16 microstepping
constexpr float kGearRatio   = 1.0f;
constexpr float kStepsPerDeg = kStepsPerRev * kGearRatio / 360.0f;
constexpr float kMaxSpeed    = 667.0f;          // steps/s (was 1500 us per step)
constexpr float kAccel       = 2000.0f;         // steps/s^2

constexpr int kSweepDeg = 180;                  // base sweeps -kSweepDeg <-> +kSweepDeg

#endif
