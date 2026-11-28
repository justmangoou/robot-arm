#include "servo_joints.h"

static constexpr uint32_t kPwmHz = 50;
static constexpr uint8_t kPwmBits = 14;
static constexpr uint32_t kUpdateMs = 20;
static const char *const kSaveKey[NUM_SERVOS] = {"s0", "s1", "s2", "s3"};

void ServoJoints::setup() {
  prefs_.begin("servo", false);

  for (int i = 0; i < NUM_SERVOS; i++) {
    const ServoConfig &cfg = kServoCfg[i];
    if (ledcSetup(i, kPwmHz, kPwmBits) == 0) {
      Serial.printf("PWM setup failed: %s\r\n", cfg.name);
    }
    ledcAttachPin(cfg.pin, i);  // duty 0: no pulses yet

    float saved = prefs_.getFloat(kSaveKey[i], cfg.homeDeg);
    joints_[i].angle = constrain(saved, cfg.minDeg, cfg.maxDeg);
    joints_[i].target = joints_[i].angle;
  }

  lastUpdateMs_ = millis();
}

// ---- Commands ----

void ServoJoints::moveTo(int n, float deg) {
  const ServoConfig &cfg = kServoCfg[n];
  Joint &joint = joints_[n];

  joint.target = constrain(deg, cfg.minDeg, cfg.maxDeg);
  if (!joint.powered) {
    joint.waiting = true;  // update() wakes it
  }

  Serial.printf("%s (GPIO%d) -> %.1f%s\r\n", cfg.name, cfg.pin, joint.target,
                joint.target != deg ? " (limited)" : "");
}

void ServoJoints::home() {
  for (int i = 0; i < NUM_SERVOS; i++) {
    moveTo(i, kServoCfg[i].homeDeg);
  }
}

void ServoJoints::stop() {
  for (int i = 0; i < NUM_SERVOS; i++) {
    Joint &joint = joints_[i];
    joint.waiting = false;
    if (joint.target == joint.angle) {
      continue;
    }
    joint.target = joint.angle;
    if (joint.powered) {
      save(i);
    }
  }
}

void ServoJoints::printStatus() const {
  for (int i = 0; i < NUM_SERVOS; i++) {
    const ServoConfig &cfg = kServoCfg[i];
    Serial.printf("S%d %-8s %.1f%s  (GPIO%d, %.1f to %.1f)\r\n", i, cfg.name, joints_[i].angle,
                  joints_[i].powered ? "" : " off", cfg.pin, cfg.minDeg, cfg.maxDeg);
  }
}

// ---- Motion ----

void ServoJoints::update() {
  uint32_t now = millis();
  if (now - lastUpdateMs_ < kUpdateMs) {
    return;
  }
  lastUpdateMs_ = now;

  wakeNext(now);
  for (int i = 0; i < NUM_SERVOS; i++) {
    ramp(i);
  }
}

void ServoJoints::wakeNext(uint32_t now) {
  if (anyWoken_ && now - lastWakeMs_ < kServoWakeGapMs) {
    return;
  }

  for (int i = 0; i < NUM_SERVOS; i++) {
    Joint &joint = joints_[i];
    if (!joint.waiting) {
      continue;
    }

    joint.waiting = false;
    joint.powered = true;
    anyWoken_ = true;
    lastWakeMs_ = now;
    write(i, joint.angle);  // start from the saved position, then ramp
    save(i);
    return;  // only one per gap
  }
}

void ServoJoints::ramp(int n) {
  Joint &joint = joints_[n];
  if (!joint.powered || joint.angle == joint.target) {
    return;
  }

  float maxStep = kServoCfg[n].speed * kUpdateMs / 1000.0f;
  write(n, armmath::stepTowards(joint.angle, joint.target, maxStep));
  if (joint.angle == joint.target) {
    save(n);  // only on arrival, to spare the flash
  }
}

// ---- Hardware ----

void ServoJoints::write(int n, float deg) {
  const ServoConfig &cfg = kServoCfg[n];
  joints_[n].angle = deg;
  float us = armmath::servoPulseUs(deg, cfg.minUs, cfg.maxUs);
  ledcWrite(n, armmath::pulseToDuty(us, kPwmHz, kPwmBits));
}

void ServoJoints::save(int n) {
  prefs_.putFloat(kSaveKey[n], joints_[n].angle);
}
