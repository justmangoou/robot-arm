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
//    push against sticking        TUNE DITHER n d        no (kDitherDeg)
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
  {"gripper",    10,    0.0f,  180.0f,  500,  2400,  90.0f,  90.0f, 150.0f},  // S3, J5: MG90S 180
};
// clang-format on

// Servos are woken one at a time, this far apart, so their first moves never draw current
// together (brown-out reset).
constexpr uint32_t kServoWakeGapMs = 700;

// Slow moves stick and jump (servo deadband + friction). A small +/- push on alternate pulses keeps
// them sliding. Only while moving, and faded out with speed: fast moves do not stick.
// Measured on the arm with tools/shake_cam.py (25/12), together with deadband help (DB) 1.2 on S0..S2.
// The wrist steps mostly when its angle decreases; this helps, the rest is in the servo. Other values live:
// TUNE DITHER n d, TUNE LEAD n d (RAM only, back to these / the saved DB after a restart).
constexpr float kDitherDeg[NUM_SERVOS] = {0.6f, 0.6f, 0.6f, 0.0f};
constexpr float kDitherFullVel = 15.0f;  // deg/s: full dither up to this speed,
constexpr float kDitherZeroVel = 35.0f;  // none from this speed on

// --------------------------------------------------------------------------------------------
// 3. J5 GRIPPER ROTATION: MG90S 180 deg, an ordinary servo (S3)
// --------------------------------------------------------------------------------------------
//  Takes S3, J, JS, H, REACH, LIM 3, SETHOME 3 like the other joints. Fit the horn with the
//  servo at 90 deg (S3 90) and the gripper in the middle of its turn. The settings saved by the
//  old 360 deg servo (angle, limits, home) are cleared once, at the first start (servo_joints.cpp).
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

// --------------------------------------------------------------------------------------------
// 6. MASTER ARM: 5 pots + suction switch, read by 2 x ADS1115 (docs/context/MACH_DIEN_NOI_CHAN.md)
// --------------------------------------------------------------------------------------------
//  The board only reads and reports raw counts ("MIMIC 1" -> "A j1 j2 j3 j4 j5 sw vref" every
//  kMasterReportMs). The PC app turns them into joint angles, filters them and moves the arm.
//  Each reading is split over several loop() passes, one I2C transaction at a time, so the
//  base's STEP pulses never wait more than one short transaction.
constexpr uint8_t MASTER_SDA_PIN = 6;
constexpr uint8_t MASTER_SCL_PIN = 7;
constexpr uint32_t kMasterI2cHz = 400000;
constexpr uint16_t kMasterI2cTimeoutMs = 3;  // a stuck bus must not hold up the stepper
constexpr uint32_t kMasterReportMs = 20;     // 50 lines per second
constexpr uint32_t kMasterConvUs = 2400;     // one conversion at 475 SPS takes ~2.1 ms (+10 % clock)
constexpr uint32_t kMasterErrorMs = 1000;    // "A ERR 0x.." at most this often per module

struct MasterChannel {
  // ADS1115 I2C address: 0x48 = ADDR to GND (module #1), 0x49 = ADDR to 3V3 (module #2).
  // Module #1 is also found at 0x4A (ADDR to SDA) or 0x4B (ADDR to SCL): see kMasterAltAddr.
  uint8_t addr;
  // ADS1115 input multiplexer (datasheet, config register MUX bits):
  //   4..7 = A0..A3 against the module's GND (kSingle(n) below)
  //   0 = A0 - A1, 1 = A0 - A3, 2 = A1 - A3, 3 = A2 - A3 (differential)
  uint8_t mux;
};
constexpr uint8_t kSingle(uint8_t ain) { return 4 + ain; }
constexpr uint8_t kDiffA0A1 = 0;
constexpr uint8_t kDiffA1A3 = 2;
//  Order = the order of the numbers in the "A" line: J1 J2 J3 J4 J5, switch, 3V3 reference.
//  Wiring as built (all single-ended). Ready but NOT wired (23/12, Vinh kept the old wiring): base
//  pot read differentially at the pot, against the shared-GND noise. To use it, move the base wiper
//  to 0x49 A0, solder sense wires from the pot's own GND pin -> 0x49 A1 and 3V3 pin -> 0x49 A3, and
//  change J1 to {0x49, kDiffA0A1} and the last line to {0x49, kDiffA1A3} (span, ~ -26400); J4 and the switch must then move off 0x49 A2 / A1 (24/12 they are there). The app
//  (master_filter.BaseRatio) then takes J1 / span by itself; with the old wiring it leaves J1 alone.
constexpr MasterChannel kMasterChannels[] = {
    {0x48, kSingle(3)},  // J1 base pot
    {0x48, kSingle(2)},  // J2 shoulder pot
    {0x48, kSingle(1)},  // J3 elbow pot
    {0x49, kSingle(2)},  // J4 wrist pot (moved to #2 A2 by Vinh, 24/12)
    {0x48, kSingle(0)},  // J5 gripper turn pot: input now empty (not used by the app, 23/12)
    {0x49, kSingle(1)},  // suction switch: ~3.3 V = suck, ~0 V = release (moved to #2 A1, 24/12)
    {0x49, kSingle(3)},  // 3V3 (optional, for drift correction; reads ~0 if not wired): input empty
};
constexpr int kMasterNumChannels = sizeof(kMasterChannels) / sizeof(kMasterChannels[0]);
// Where module #1 (written 0x48 above) is looked for when 0x48 does not answer. Its ADDR pin should
// be on GND, but on Vinh's module that holds SDA low (21/12), so it may be wired to SDA instead.
constexpr uint8_t kMasterAltAddr[] = {0x48, 0x4A, 0x4B};
