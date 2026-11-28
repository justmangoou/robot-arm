#include "base_encoder.h"
#include <Wire.h>
#include "config.h"

void BaseEncoder::setup() {
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, 400000);
  Wire.setTimeOut(5);  // a missing sensor must not stall the stepper
  sensor_.begin();

  prefs_.begin("base", false);
  zeroRaw_ = prefs_.getUShort("zero", 0);
  hasZero_ = prefs_.getBool("hasZero", false);
  direction_ = prefs_.getInt("dir", 0);
}

// ---- Sensor ----

bool BaseEncoder::connected() {
  return sensor_.isConnected();
}

bool BaseEncoder::magnetPresent() {
  return connected() && sensor_.magnetDetected();
}

const char *BaseEncoder::magnetStatus() {
  if (!connected()) {
    return "sensor not found";
  }
  if (!sensor_.magnetDetected()) {
    return "no magnet";
  }
  if (sensor_.magnetTooStrong()) {
    return "magnet too close";
  }
  if (sensor_.magnetTooWeak()) {
    return "magnet too far";
  }
  return "ok";
}

bool BaseEncoder::readRaw(uint16_t &raw) {
  raw = sensor_.rawAngle();
  return sensor_.lastError() == AS5600_OK;
}

// ---- Base angle ----

bool BaseEncoder::readDeg(float &deg) {
  uint16_t raw;
  if (!calibrated() || !readRaw(raw)) {
    return false;
  }
  deg = rawToDeg(raw);
  return true;
}

float BaseEncoder::rawToDeg(uint16_t raw) const {
  int sign = direction_ == 0 ? 1 : direction_;
  return sign * armmath::degBetweenCounts(zeroRaw_, raw);
}

// ---- Calibration ----

void BaseEncoder::saveZero(uint16_t raw) {
  zeroRaw_ = raw;
  hasZero_ = true;
  prefs_.putUShort("zero", zeroRaw_);
  prefs_.putBool("hasZero", true);
}

void BaseEncoder::saveDirection(int direction) {
  direction_ = direction;
  prefs_.putInt("dir", direction_);
}

void BaseEncoder::forget() {
  prefs_.clear();
  zeroRaw_ = 0;
  hasZero_ = false;
  direction_ = 0;
}
