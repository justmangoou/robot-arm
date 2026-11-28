// Pump + 3/2 valve on one MOSFET output: on = pick up, off = release.
#pragma once
#include <Arduino.h>

class Suction {
 public:
  void setup();
  void set(bool on);
  bool isOn() const {
    return on_;
  }

 private:
  bool on_ = false;
};
