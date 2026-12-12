// Base rotation: NEMA17 stepper, open loop (no encoder).
//
// The angle comes from the step count. It is saved in flash once the base has stood still for
// a moment, so after a reset or power-off the base starts from where it stopped. If it was
// turned by hand meanwhile, turn it back to the zero mark and type Z.
#pragma once
#include <Arduino.h>
#include <AccelStepper.h>
#include <Preferences.h>
#include "config.h"

class BaseAxis {
 public:
  BaseAxis();
  void setup();
  void update();  // call every loop

  // Motion
  void moveTo(float deg);
  void stop();  // decelerate and stay there

  // Setup commands
  void setZero();  // current position becomes 0 (saved)
  // Step scale (saved): x1 = the steps per degree in config.h. Set by hand from
  // "commanded this many degrees, the base turned that many" (BFIX).
  void setScale(float scale);
  void fixScale(float commandedDeg, float realDeg);
  void printScale();
  void setSpeed(float degPerSec);  // saved
  void printSpeed();
  // Suction on: speed and acceleration x kCarryBaseSpeed (also for a move already running).
  void setCarry(bool on);

  void printStatus();

 private:
  bool isBusy() {
    return stepper_.distanceToGo() != 0;
  }
  bool refuseIfBusy();  // true (and says so) while the base is moving

  float commandedDeg();  // where the step count says the base is
  void setCommandedDeg(float deg);
  void savePosition();

  float stepsPerDeg() const;
  long toSteps(float deg) const;
  void applyScale(float scale);  // keeps the current angle and the speed in deg/s
  void applySpeed();             // speed_ (x kCarryBaseSpeed when carrying) to the stepper

  AccelStepper stepper_;
  Preferences prefs_;
  float scale_ = 1.0f;
  float speed_ = kBaseDefaultSpeed;  // deg/s
  bool carry_ = false;               // suction on: slower
  bool moving_ = false;              // a move is running (to report its end once)
  bool unsaved_ = false;             // stopped, position not yet written to flash
  uint32_t stoppedMs_ = 0;
};
