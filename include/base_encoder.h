// AS5600 on the base: readings, magnet health, and the calibration saved in flash.
#pragma once
#include <Arduino.h>
#include <AS5600.h>
#include <Preferences.h>

class BaseEncoder {
 public:
  void setup();

  // Sensor
  bool connected();
  bool magnetPresent();
  const char *magnetStatus();
  bool readRaw(uint16_t &raw);  // 0..4095; false if the sensor does not answer

  // Base angle, measured from the saved zero
  bool readDeg(float &deg);  // false if not calibrated or the read fails
  float rawToDeg(uint16_t raw) const;

  // Calibration
  bool calibrated() const {
    return direction_ != 0;
  }
  int direction() const {
    return direction_;
  }
  bool hasZero() const {
    return hasZero_;
  }
  void saveZero(uint16_t raw);
  void saveDirection(int direction);  // +1 or -1
  void forget();

 private:
  AS5600 sensor_;
  Preferences prefs_;
  uint16_t zeroRaw_ = 0;
  bool hasZero_ = false;
  int direction_ = 0;  // 0 = not calibrated
};
