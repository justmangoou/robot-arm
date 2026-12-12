#include "base_axis.h"
#include "config.h"

static constexpr float kMinScale = 0.05f;
static constexpr float kMaxScale = 50.0f;
// Wait this long after the base stops before writing its angle to flash: the gamepad sends
// many short moves, and writing on each would wear the flash and stall the loop.
static constexpr uint32_t kSaveIdleMs = 1000;

BaseAxis::BaseAxis() : stepper_(AccelStepper::DRIVER, STEPPER_STEP_PIN, STEPPER_DIR_PIN) {}

float BaseAxis::stepsPerDeg() const {
  return kStepsPerDeg * scale_;
}

long BaseAxis::toSteps(float deg) const {
  return armmath::degToSteps(deg, stepsPerDeg());
}

void BaseAxis::applyScale(float scale) {
  float deg = commandedDeg();
  scale_ = scale;
  applySpeed();  // same deg/s whatever the scale
  setCommandedDeg(deg);
}

void BaseAxis::applySpeed() {
  float v = speed_ * (carry_ ? kCarryBaseSpeed : 1.0f);
  stepper_.setMaxSpeed(v * stepsPerDeg());
  stepper_.setAcceleration(v * kBaseAccelFactor * stepsPerDeg());
}

// Allowed while moving: AccelStepper picks up the new speed on its next step.
void BaseAxis::setCarry(bool on) {
  if (on != carry_) {
    carry_ = on;
    applySpeed();
  }
}

void BaseAxis::setup() {
  prefs_.begin("basemot", false);
  float speed = prefs_.getFloat("speed", kBaseDefaultSpeed);
  speed_ = speed >= kBaseMinSpeed && speed <= kBaseMaxSpeed ? speed : kBaseDefaultSpeed;
  float saved = prefs_.getFloat("scale", 1.0f);
  applyScale(saved >= kMinScale && saved <= kMaxScale ? saved : 1.0f);
  // start from where it stopped last time
  setCommandedDeg(constrain(prefs_.getFloat("pos", 0.0f), kBaseMinDeg, kBaseMaxDeg));
  stepper_.enableOutputs();  // makes STEP and DIR outputs; EN is wired to GND
}

// ---- Motion ----

void BaseAxis::moveTo(float deg) {
  float limited = constrain(deg, kBaseMinDeg, kBaseMaxDeg);
  Serial.printf("base -> %.1f%s\r\n", limited, limited != deg ? " (limited)" : "");
  stepper_.moveTo(toSteps(limited));
  moving_ = true;
  unsaved_ = false;
}

void BaseAxis::stop() {
  stepper_.stop();  // sets a new target just far enough ahead to decelerate
}

void BaseAxis::update() {
  stepper_.run();

  if (moving_ && !isBusy()) {
    moving_ = false;
    unsaved_ = true;
    stoppedMs_ = millis();
    Serial.printf("base at %.1f\r\n", commandedDeg());
  }
  if (unsaved_ && millis() - stoppedMs_ >= kSaveIdleMs) {
    savePosition();
  }
}

// ---- Setup ----

void BaseAxis::setZero() {
  if (refuseIfBusy()) {
    return;
  }
  stepper_.setCurrentPosition(0);
  savePosition();
  Serial.print("zero saved\r\n");
}

void BaseAxis::setScale(float scale) {
  if (refuseIfBusy()) {
    return;
  }
  if (scale < kMinScale || scale > kMaxScale) {
    Serial.printf("scale must be %.2f to %.0f\r\n", kMinScale, kMaxScale);
    return;
  }
  applyScale(scale);
  prefs_.putFloat("scale", scale_);
  printScale();
}

void BaseAxis::fixScale(float commandedDeg, float realDeg) {
  if (fabsf(commandedDeg) < 1.0f || fabsf(realDeg) < 1.0f) {
    Serial.print("both angles must be at least 1 deg\r\n");
    return;
  }
  setScale(scale_ * fabsf(commandedDeg) / fabsf(realDeg));
}

void BaseAxis::printScale() {
  Serial.printf("base scale %.3f (%.2f steps/deg)\r\n", scale_, stepsPerDeg());
}

// Allowed while moving: AccelStepper picks up the new speed on its next step.
void BaseAxis::setSpeed(float degPerSec) {
  if (degPerSec < kBaseMinSpeed || degPerSec > kBaseMaxSpeed) {
    Serial.printf("speed must be %.0f to %.0f deg/s\r\n", kBaseMinSpeed, kBaseMaxSpeed);
    return;
  }
  speed_ = degPerSec;
  applySpeed();
  prefs_.putFloat("speed", speed_);
  printSpeed();
}

void BaseAxis::printSpeed() {
  Serial.printf("base speed %.0f deg/s\r\n", speed_);
}

void BaseAxis::printStatus() {
  Serial.printf("base      %.1f (open loop)%s\r\n", commandedDeg(), isBusy() ? " moving" : "");
}

// ---- Helpers ----

bool BaseAxis::refuseIfBusy() {
  if (!isBusy()) {
    return false;
  }
  Serial.print("base is moving, wait or type X\r\n");
  return true;
}

float BaseAxis::commandedDeg() {
  return armmath::stepsToDeg(stepper_.currentPosition(), stepsPerDeg());
}

void BaseAxis::setCommandedDeg(float deg) {
  stepper_.setCurrentPosition(toSteps(deg));
}

void BaseAxis::savePosition() {
  unsaved_ = false;
  prefs_.putFloat("pos", commandedDeg());
}
