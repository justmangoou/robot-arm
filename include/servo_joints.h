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
  // Moves several joints so they all arrive together. has[n] false = leave joint n alone.
  void moveMany(const float deg[NUM_SERVOS], const bool has[NUM_SERVOS]);
  // For a stream of close targets (gamepad, dragging): each joint chases its latest target at its
  // own speed and acceleration, keeping its velocity between commands. No echo, no re-sync.
  // vel: how fast each target is moving (deg/s), sent by the app; without it the joint just
  // chases the target. Never estimated from arrival times: USB delivers packets unevenly.
  void streamTo(const float deg[NUM_SERVOS], const bool has[NUM_SERVOS], const float vel[NUM_SERVOS]);
  void stop();  // hold where they are
  // Stop sending pulses to joint n (all if n < 0): the servo goes limp and stops pushing, e.g.
  // against a stop it was driven into. The next command wakes it again from its last angle.
  void release(int n);
  void printStatus() const;
  // Suction on: top speed and acceleration x kCarryServoSpeed (also for moves already running).
  void setCarry(bool on);

  // Saved poses: home (arm straight up) and reach (stretched out flat, tool pointing down).
  enum Pose { kHome, kReach, kNumPoses };
  void goPose(Pose p);    // all joints together
  void savePose(Pose p);  // current positions become that pose (saved in flash)
  void setPoseJoint(Pose p, int n, float deg);  // one joint of a pose (e.g. after a servo swap)

  // Software limits, saved in flash; start as kServoCfg's. Returns false if the range is invalid.
  bool setLimits(int n, float lo, float hi);
  float minDeg(int n) const {
    return minDeg_[n];
  }
  float maxDeg(int n) const {
    return maxDeg_[n];
  }
  void printLimits(int n) const;  // in the same format as the help text

  // Deadband help for slow streamed moves: while a joint follows a moving stream target, its
  // pulse leads by this much in the direction of travel, so the servo starts following at once
  // instead of waiting until the error passes its deadband (stop-go steps, one servo after the
  // other). Dropped when the stream stops: less than the deadband, so the servo stays put.
  void setDeadband(int n, float deg);  // joint n (or all if n < 0), 0..2 deg, saved
  void printDeadband() const;

  // Smoothness settings to try on the real arm: RAM only, config.h values after a restart.
  void tuneDither(int n, float deg);    // see kDitherDeg, 0..1 deg
  void tuneLead(int n, float deg);      // setDeadband() without saving
  void printTune() const;

 private:
  struct Joint {
    float angle = 0;       // position being driven now
    float target = 0;      // position to ramp to
    bool powered = false;  // receiving pulses
    bool waiting = false;  // commanded, not yet woken
    float vel = 0;         // deg/s, signed
    float maxVel = 0;      // limits for the current move (lowered to keep a group in step)
    float accel = 0;
    bool stream = false;      // following a JS stream: smooth chase instead of stop-at-target
    float ffVel = 0;          // deg/s: how fast the streamed target is moving (feed-forward)
    uint32_t streamMs = 0;    // when the last streamed target came in
    bool unsaved = false;     // arrived, angle not yet written to flash
    bool ditherUp = false;    // which way the next dither push goes
    uint32_t arrivedMs = 0;   // when it arrived; saved once it has stayed put for a while
  };

  void aim(int n, float deg, float maxVel, float accel);  // set target and limits for the move

  void wakeNext(uint32_t now);
  void ramp(int n);              // one step towards the target
  // send the pulse for this angle (+ extra, a pulse-only offset that is not the joint's angle)
  void write(int n, float deg, float extra = 0);
  void save(int n);              // remember the angle in flash
  void arrived(int n);           // save later, once the joint has been still for kSaveIdleMs

  Joint joints_[NUM_SERVOS];
  float poseDeg_[kNumPoses][NUM_SERVOS];
  bool hasPose_[kNumPoses] = {};
  float deadband_[NUM_SERVOS] = {};  // deg per joint, see setDeadband()
  float dither_[NUM_SERVOS] = {kDitherDeg[0], kDitherDeg[1], kDitherDeg[2], kDitherDeg[3]};
  float minDeg_[NUM_SERVOS];
  float maxDeg_[NUM_SERVOS];
  Preferences prefs_;
  uint32_t lastUpdateMs_ = 0;
  uint32_t lastWakeMs_ = 0;
  bool anyWoken_ = false;
  float speedScale_ = 1.0f;  // kCarryServoSpeed while carrying
};
