// The four hobby servos, driven straight from the ESP32's PWM (LEDC) and ramped to their targets.
//
// A hobby servo cannot report its position and rushes to the first pulse it gets. So:
//   - no pulses are sent until a joint is first commanded,
//   - that first pulse is the position saved in flash,
//   - joints are woken one at a time.
#pragma once
#include <Arduino.h>
#include <Preferences.h>
#include "config.h"

class ServoJoints {
 public:
  void setup();   // nothing moves yet
  void update();  // call every loop

  void moveTo(int n, float deg);
  void home();
  void stop();  // hold where they are
  void printStatus() const;

 private:
  struct Joint {
    float angle = 0;       // position being driven now
    float target = 0;      // position to ramp to
    bool powered = false;  // receiving pulses
    bool waiting = false;  // commanded, not yet woken
  };

  void wakeNext(uint32_t now);
  void ramp(int n);              // one step towards the target
  void write(int n, float deg);  // send the pulse for this angle
  void save(int n);              // remember the angle in flash

  Joint joints_[NUM_SERVOS];
  Preferences prefs_;
  uint32_t lastUpdateMs_ = 0;
  uint32_t lastWakeMs_ = 0;
  bool anyWoken_ = false;
};
