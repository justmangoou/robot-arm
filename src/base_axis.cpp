#include "base_axis.h"
#include "config.h"

static constexpr int kMaxReadFailures = 3;

static long toSteps(float deg) {
  return armmath::degToSteps(deg, kStepsPerDeg);
}

BaseAxis::BaseAxis() : stepper_(AccelStepper::DRIVER, STEPPER_STEP_PIN, STEPPER_DIR_PIN) {}

void BaseAxis::setup() {
  stepper_.setMaxSpeed(kBaseMaxSpeed);
  stepper_.setAcceleration(kBaseAccel);
  stepper_.enableOutputs();  // makes STEP and DIR outputs; EN is wired to GND

  encoder_.setup();
  float deg;
  if (encoder_.readDeg(deg)) {
    setCommandedDeg(deg);  // absolute position is known at once
  }
}

// ---- Motion ----

void BaseAxis::moveTo(float deg) {
  if (state_ == State::Fault) {
    Serial.print("base is in fault, type CLEAR\r\n");
    return;
  }
  if (isCalibrating()) {
    Serial.print("calibrating, wait or type X\r\n");
    return;
  }
  if (encoder_.calibrated()) {
    float measured;
    if (!encoder_.magnetPresent() || !encoder_.readDeg(measured)) {
      Serial.printf("base not moved: encoder %s\r\n", encoder_.magnetStatus());
      return;
    }
    if (!isBusy()) {
      setCommandedDeg(measured);  // start from the real angle
    }
  }

  float limited = constrain(deg, kBaseMinDeg, kBaseMaxDeg);
  Serial.printf("base -> %.1f%s%s\r\n", limited, limited != deg ? " (limited)" : "",
                encoder_.calibrated() ? "" : " (open loop)");
  startMove(limited);
}

void BaseAxis::stop() {
  if (!isBusy()) {
    return;
  }
  stepper_.stop();  // sets a new target just far enough ahead to decelerate
  stopping_ = true;
  state_ = State::Moving;
}

void BaseAxis::startMove(float deg) {
  target_ = deg;
  stopping_ = false;
  corrections_ = 0;
  readFailures_ = 0;
  stepper_.moveTo(toSteps(deg));
  enter(State::Moving);
}

// ---- State machine ----

void BaseAxis::update() {
  stepper_.run();

  switch (state_) {
    case State::Moving:
      updateMoving();
      break;

    case State::Settling:
      if (millis() - timerMs_ >= kSettleMs) {
        finishMove();
      }
      break;

    case State::CalMoving:
      if (stepper_.distanceToGo() == 0) {
        enter(State::CalSettling);
      }
      break;

    case State::CalSettling:
      if (millis() - timerMs_ >= kSettleMs) {
        finishCalibration();
      }
      break;

    case State::Idle:
    case State::Fault:
      break;
  }
}

void BaseAxis::enter(State next) {
  state_ = next;
  timerMs_ = millis();
}

void BaseAxis::updateMoving() {
  if (encoder_.calibrated() && millis() - timerMs_ >= kEncoderCheckMs) {
    timerMs_ = millis();
    checkFollowing();
    if (state_ != State::Moving) {
      return;  // faulted
    }
  }

  if (stepper_.distanceToGo() != 0) {
    return;
  }

  if (encoder_.calibrated() && !stopping_) {
    enter(State::Settling);
  } else {
    state_ = State::Idle;
    Serial.printf("base at %.1f\r\n", commandedDeg());
  }
}

void BaseAxis::checkFollowing() {
  float measured;
  if (!readEncoder(measured)) {
    return;
  }
  if (fabsf(armmath::wrapDeg(measured - commandedDeg())) > kFollowErrorDeg) {
    fault("motor not following (stalled, no 12V, or wrong direction)");
  }
}

void BaseAxis::finishMove() {
  float measured;
  if (!readEncoder(measured)) {
    return;
  }

  if (fabsf(target_ - measured) <= kPositionTolDeg) {
    state_ = State::Idle;
    Serial.printf("base at %.1f\r\n", measured);
  } else if (corrections_ < kMaxCorrections) {
    corrections_++;
    setCommandedDeg(measured);
    stepper_.moveTo(toSteps(target_));
    enter(State::Moving);
  } else {
    state_ = State::Idle;
    Serial.printf("WARNING: base at %.1f, target %.1f not reached\r\n", measured, target_);
  }
}

// ---- Calibration and zero ----

void BaseAxis::calibrate() {
  if (refuseIfBusy()) {
    return;
  }
  if (!encoder_.magnetPresent() || !encoder_.readRaw(calStartRaw_)) {
    Serial.printf("cannot calibrate: encoder %s\r\n", encoder_.magnetStatus());
    return;
  }
  stopping_ = false;
  stepper_.move(toSteps(kCalibrationDeg));
  enter(State::CalMoving);
  Serial.printf("calibrating: base will move %.0f deg and back\r\n", kCalibrationDeg);
}

void BaseAxis::finishCalibration() {
  state_ = State::Idle;
  uint16_t raw;
  if (!encoder_.readRaw(raw)) {
    Serial.print("CAL FAILED: encoder stopped answering\r\n");
    return;
  }

  float moved = armmath::degBetweenCounts(calStartRaw_, raw);
  float ratio = fabsf(moved) / kCalibrationDeg;  // 1.0 = encoder agrees with the step count

  if (ratio < 0.2f) {
    Serial.printf("CAL FAILED: encoder moved %.1f deg. Check 12V, motor wires and magnet\r\n",
                  moved);
    return;
  }
  if (fabsf(ratio - 1.0f) > 0.15f) {
    Serial.printf("CAL FAILED: moved %.1f deg, expected %.1f. Check kMicrosteps and kGearRatio\r\n",
                  fabsf(moved), kCalibrationDeg);
    return;
  }

  if (!encoder_.hasZero()) {
    encoder_.saveZero(calStartRaw_);
  }
  encoder_.saveDirection(moved > 0 ? 1 : -1);
  setCommandedDeg(encoder_.rawToDeg(raw));
  Serial.printf("CAL OK: direction %+d, scale %.2f. Closed loop on\r\n", encoder_.direction(),
                ratio);

  // Return to where calibration started
  startMove(constrain(encoder_.rawToDeg(calStartRaw_), kBaseMinDeg, kBaseMaxDeg));
}

void BaseAxis::setZero() {
  if (refuseIfBusy()) {
    return;
  }

  uint16_t raw;
  if (encoder_.magnetPresent() && encoder_.readRaw(raw)) {
    encoder_.saveZero(raw);
    Serial.print("zero saved\r\n");
  } else if (encoder_.calibrated()) {
    Serial.printf("zero not saved: encoder %s\r\n", encoder_.magnetStatus());
    return;
  } else {
    Serial.print("zero set until power-off (no encoder)\r\n");
  }
  stepper_.setCurrentPosition(0);
}

void BaseAxis::forgetCalibration() {
  if (refuseIfBusy()) {
    return;
  }
  encoder_.forget();
  stepper_.setCurrentPosition(0);
  state_ = State::Idle;
  Serial.print("calibration erased, base is open loop\r\n");
}

// ---- Faults ----

bool BaseAxis::readEncoder(float &deg) {
  if (encoder_.readDeg(deg)) {
    readFailures_ = 0;
    return true;
  }
  if (++readFailures_ >= kMaxReadFailures) {
    fault("encoder stopped answering");
  }
  return false;
}

void BaseAxis::fault(const char *reason) {
  stepper_.setCurrentPosition(
      stepper_.currentPosition());  // stops at once: zeroes speed and target
  state_ = State::Fault;
  Serial.printf("FAULT: %s. Base stopped, type CLEAR\r\n", reason);
}

void BaseAxis::clearFault() {
  if (state_ != State::Fault) {
    Serial.print("no fault\r\n");
    return;
  }
  readFailures_ = 0;
  state_ = State::Idle;
  Serial.print("fault cleared\r\n");
}

// ---- Reports ----

void BaseAxis::printStatus() {
  float measured;
  if (encoder_.readDeg(measured)) {
    Serial.printf("base      %.1f (closed loop)", measured);
  } else if (encoder_.calibrated()) {
    Serial.print("base      unknown (encoder not answering)");
  } else {
    Serial.printf("base      %.1f (open loop)", commandedDeg());
  }
  Serial.printf("%s%s\r\n", isBusy() ? " moving" : "", state_ == State::Fault ? " FAULT" : "");
}

void BaseAxis::printEncoder() {
  uint16_t raw;
  if (!encoder_.connected() || !encoder_.readRaw(raw)) {
    Serial.print("encoder: sensor not found (check SDA, SCL, 3V3, GND)\r\n");
    return;
  }
  Serial.printf("encoder: raw=%u magnet=%s calibrated=%s", raw, encoder_.magnetStatus(),
                encoder_.calibrated() ? "yes" : "no");
  if (encoder_.calibrated()) {
    Serial.printf(" angle=%.1f", encoder_.rawToDeg(raw));
  }
  Serial.print("\r\n");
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
  return armmath::stepsToDeg(stepper_.currentPosition(), kStepsPerDeg);
}

void BaseAxis::setCommandedDeg(float deg) {
  stepper_.setCurrentPosition(toSteps(deg));
}
