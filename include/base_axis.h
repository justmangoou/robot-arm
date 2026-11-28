// Base rotation: stepper motion, closed on the AS5600 once calibrated.
//
// Not calibrated: open loop, 0 = position at power-up.
// Calibrated:     absolute angle from the saved zero, the target is checked and corrected after
//                 each move, and the motor stops with a fault if it does not follow.
#pragma once
#include <Arduino.h>
#include <AccelStepper.h>
#include "base_encoder.h"

class BaseAxis {
 public:
  BaseAxis();
  void setup();
  void update();  // call every loop

  // Motion
  void moveTo(float deg);
  void stop();  // decelerate and stay there

  // Setup commands
  void calibrate();  // learn the encoder direction and check the step scaling
  void setZero();    // current position becomes 0
  void forgetCalibration();
  void clearFault();

  // Reports
  void printStatus();
  void printEncoder();

 private:
  enum class State {
    Idle,
    Moving,       // travelling to target_
    Settling,     // arrived, waiting before measuring
    CalMoving,    // CAL test move
    CalSettling,  // CAL waiting before measuring
    Fault
  };

  bool isBusy() const {
    return state_ != State::Idle && state_ != State::Fault;
  }
  bool isCalibrating() const {
    return state_ == State::CalMoving || state_ == State::CalSettling;
  }
  bool refuseIfBusy();  // true (and says so) while the base is moving

  float commandedDeg();  // where the step count says the base is
  void setCommandedDeg(float deg);

  void enter(State next);  // change state and restart the state timer
  void startMove(float deg);
  void updateMoving();
  void checkFollowing();
  void finishMove();
  void finishCalibration();

  bool readEncoder(float &deg);  // faults after repeated failures
  void fault(const char *reason);

  AccelStepper stepper_;
  BaseEncoder encoder_;

  State state_ = State::Idle;
  uint32_t timerMs_ = 0;
  float target_ = 0;
  bool stopping_ = false;  // X pressed: do not correct towards the target
  int corrections_ = 0;
  int readFailures_ = 0;
  uint16_t calStartRaw_ = 0;
};
