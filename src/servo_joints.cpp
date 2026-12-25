#include "servo_joints.h"

static constexpr uint32_t kPwmHz = 50;
static constexpr uint8_t kPwmBits = 14;
static constexpr uint32_t kUpdateMs = 20;
// A stream of targets (gamepad, dragging) arrives many times a second; writing flash on each
// arrival would wear it and stall the loop (and the stepper) for milliseconds every time.
static constexpr uint32_t kSaveIdleMs = 1000;
static constexpr float kStreamTau = 0.10f;      // s: how closely a joint follows a JS stream
static constexpr float kLeadFullVel = 1.5f;     // deg/s: from this speed the full deadband lead
static constexpr uint32_t kStreamHoldMs = 80;   // a stream target older than this carries no speed
static const char *const kSaveKey[NUM_SERVOS] = {"s0", "s1", "s2", "s3"};
static const char kPosePrefix[] = {'h', 'r'};  // flash keys h0..h3, r0..r3
static const char *const kPoseName[] = {"home", "reach"};
static const char *const kPoseSaveCmd[] = {"SETHOME", "SETREACH"};

// Flash key like "h2" or "lo1".
static const char *key(const char *prefix, int n) {
  static char buf[8];
  snprintf(buf, sizeof(buf), "%s%d", prefix, n);
  return buf;
}

void ServoJoints::setup() {
  // "servo2": angles saved under the old pin mapping belong to other joints, so start fresh.
  prefs_.begin("servo2", false);
  // J5 was a 360 deg servo: its saved angle, limits and poses mean nothing for the 180 deg
  // one fitted now. Forget them once, so it starts from the config.h row (home 90).
  if (!prefs_.isKey("j5_180")) {
    for (const char *k : {"s3", "lo3", "hi3", "h3", "r3", "db3"}) {
      prefs_.remove(k);
    }
    prefs_.putBool("j5_180", true);
  }
  // per joint now; the loaded shoulder and elbow start higher than the old single value
  float oldDb = prefs_.getFloat("db", 0.25f);
  for (int i = 0; i < NUM_SERVOS; i++) {
    deadband_[i] = constrain(prefs_.getFloat(key("db", i), i < 2 ? max(oldDb, 0.4f) : oldDb), 0.0f, 2.0f);
  }

  for (int i = 0; i < NUM_SERVOS; i++) {
    const ServoConfig &cfg = kServoCfg[i];
    // duty 0: no pulses yet
    if (!ledcAttachChannel(cfg.pin, kPwmHz, kPwmBits, i)) {
      Serial.printf("PWM setup failed: %s\r\n", cfg.name);
    }

    minDeg_[i] = prefs_.getFloat(key("lo", i), cfg.minDeg);
    maxDeg_[i] = prefs_.getFloat(key("hi", i), cfg.maxDeg);

    float saved = prefs_.getFloat(kSaveKey[i], cfg.homeDeg);
    joints_[i].angle = constrain(saved, minDeg_[i], maxDeg_[i]);
    joints_[i].target = joints_[i].angle;
  }

  for (int p = 0; p < kNumPoses; p++) {
    char prefix[2] = {kPosePrefix[p], '\0'};
    hasPose_[p] = p == kHome || prefs_.isKey(key(prefix, 0));
    for (int i = 0; i < NUM_SERVOS; i++) {
      poseDeg_[p][i] = prefs_.getFloat(key(prefix, i), kServoCfg[i].homeDeg);
    }
  }

  lastUpdateMs_ = millis();
}

// ---- Commands ----

void ServoJoints::aim(int n, float deg, float maxVel, float accel) {
  const ServoConfig &cfg = kServoCfg[n];
  Joint &joint = joints_[n];
  joint.target = constrain(deg, minDeg_[n], maxDeg_[n]);
  joint.maxVel = constrain(maxVel, 1.0f, cfg.speed * speedScale_);
  joint.accel = constrain(accel, 5.0f, cfg.accel * speedScale_);
  joint.stream = false;  // streamTo() sets it again
  if (!joint.powered) {
    joint.waiting = true;  // update() wakes it
  }
}

void ServoJoints::moveTo(int n, float deg) {
  const ServoConfig &cfg = kServoCfg[n];
  aim(n, deg, cfg.speed, cfg.accel);
  Serial.printf("%s (GPIO%d) -> %.1f%s\r\n", cfg.name, cfg.pin, joints_[n].target,
                joints_[n].target != deg ? " (limited)" : "");
}

// Time for a rest-to-rest move of dist degrees with this speed and acceleration.
static float moveTime(float dist, float speed, float accel) {
  if (dist * accel > speed * speed) {
    return dist / speed + speed / accel;  // reaches full speed
  }
  return 2 * sqrtf(dist / accel);  // triangle profile
}

void ServoJoints::moveMany(const float deg[NUM_SERVOS], const bool has[NUM_SERVOS]) {
  // The joint that needs longest sets the pace; the others run the same profile shape,
  // scaled down to their own distance, so all of them start and finish together.
  float dist[NUM_SERVOS] = {};
  int slowest = -1;
  float longest = 0;
  for (int i = 0; i < NUM_SERVOS; i++) {
    if (!has[i]) {
      continue;
    }
    const ServoConfig &cfg = kServoCfg[i];
    dist[i] = fabsf(constrain(deg[i], minDeg_[i], maxDeg_[i]) - joints_[i].angle);
    float t = moveTime(dist[i], cfg.speed * speedScale_, cfg.accel * speedScale_);
    if (slowest < 0 || t > longest) {
      slowest = i;
      longest = t;
    }
  }
  if (slowest < 0) {
    return;
  }

  const ServoConfig &ref = kServoCfg[slowest];
  for (int i = 0; i < NUM_SERVOS; i++) {
    if (!has[i]) {
      continue;
    }
    float k = dist[slowest] > 0.01f ? dist[i] / dist[slowest] : 1.0f;
    aim(i, deg[i], ref.speed * speedScale_ * k, ref.accel * speedScale_ * k);
  }

  Serial.print("joints ->");
  for (int i = 0; i < NUM_SERVOS; i++) {
    Serial.printf(" %.1f", joints_[i].target);
  }
  Serial.print("\r\n");
}

void ServoJoints::streamTo(const float deg[NUM_SERVOS], const bool has[NUM_SERVOS],
                           const float vel[NUM_SERVOS]) {
  for (int i = 0; i < NUM_SERVOS; i++) {
    if (!has[i]) {
      continue;
    }
    Joint &joint = joints_[i];
    float next = constrain(deg[i], minDeg_[i], maxDeg_[i]);
    bool atLimit = next != deg[i];
    aim(i, next, kServoCfg[i].speed, kServoCfg[i].accel);
    joint.stream = true;
    float top = kServoCfg[i].speed * speedScale_;
    joint.ffVel = atLimit ? 0.0f : constrain(vel[i], -top, top);
    joint.streamMs = millis();
  }
}

void ServoJoints::goPose(Pose p) {
  if (!hasPose_[p]) {
    Serial.printf("%s not saved yet: set the arm there, then %s\r\n", kPoseName[p], kPoseSaveCmd[p]);
    return;
  }
  bool all[NUM_SERVOS];
  for (int i = 0; i < NUM_SERVOS; i++) {
    all[i] = true;
  }
  moveMany(poseDeg_[p], all);
}

void ServoJoints::savePose(Pose p) {
  char prefix[2] = {kPosePrefix[p], '\0'};
  for (int i = 0; i < NUM_SERVOS; i++) {
    // A joint never powered may not be where its saved angle says; use its target instead.
    poseDeg_[p][i] = joints_[i].target;
    prefs_.putFloat(key(prefix, i), poseDeg_[p][i]);
    Serial.printf("%s %s = %.1f\r\n", kPoseName[p], kServoCfg[i].name, poseDeg_[p][i]);
  }
  hasPose_[p] = true;
}

void ServoJoints::setPoseJoint(Pose p, int n, float deg) {
  char prefix[2] = {kPosePrefix[p], '\0'};
  poseDeg_[p][n] = constrain(deg, 0.0f, 180.0f);
  prefs_.putFloat(key(prefix, n), poseDeg_[p][n]);
  Serial.printf("%s %s = %.1f\r\n", kPoseName[p], kServoCfg[n].name, poseDeg_[p][n]);
}

bool ServoJoints::setLimits(int n, float lo, float hi) {
  if (n < 0 || n >= NUM_SERVOS || !(lo >= 0 && lo < hi && hi <= 180)) {
    return false;
  }
  minDeg_[n] = lo;
  maxDeg_[n] = hi;
  prefs_.putFloat(key("lo", n), lo);
  prefs_.putFloat(key("hi", n), hi);
  printLimits(n);
  return true;
}

void ServoJoints::setDeadband(int n, float deg) {
  for (int i = 0; i < NUM_SERVOS; i++) {
    if (n < 0 || n == i) {
      deadband_[i] = constrain(deg, 0.0f, 2.0f);
      prefs_.putFloat(key("db", i), deadband_[i]);
    }
  }
  printDeadband();
}

void ServoJoints::printDeadband() const {
  Serial.print("deadband");
  for (int i = 0; i < NUM_SERVOS; i++) {
    Serial.printf(" %.2f", deadband_[i]);
  }
  Serial.print(" deg\r\n");
}

// RAM only, for trying values on the real arm.
void ServoJoints::tuneDither(int n, float deg) { dither_[n] = constrain(deg, 0.0f, 1.0f); }

void ServoJoints::tuneLead(int n, float deg) { deadband_[n] = constrain(deg, 0.0f, 2.0f); }

void ServoJoints::printTune() const {
  Serial.print("tune DITHER");
  for (float d : dither_) {
    Serial.printf(" %.2f", d);
  }
  Serial.print("  LEAD");
  for (float d : deadband_) {
    Serial.printf(" %.2f", d);
  }
  Serial.print("\r\n");
}

void ServoJoints::printLimits(int n) const {
  Serial.printf("  S%d <deg>   %s %.1f to %.1f\r\n", n, kServoCfg[n].name, minDeg_[n], maxDeg_[n]);
}

void ServoJoints::stop() {
  for (int i = 0; i < NUM_SERVOS; i++) {
    Joint &joint = joints_[i];
    joint.waiting = false;
    joint.vel = 0;
    if (joint.target == joint.angle) {
      continue;
    }
    joint.target = joint.angle;
    if (joint.powered) {
      write(i, joint.angle);  // drop the lead / dither of the last moving pulse
      save(i);
    }
  }
}

void ServoJoints::release(int n) {
  for (int i = 0; i < NUM_SERVOS; i++) {
    if (n >= 0 && i != n) {
      continue;
    }
    Joint &joint = joints_[i];
    joint.waiting = false;
    joint.vel = 0;
    joint.stream = false;
    joint.target = joint.angle;
    if (joint.powered) {
      ledcWrite(kServoCfg[i].pin, 0);  // no pulses: the servo stops driving
      joint.powered = false;
      save(i);
    }
    Serial.printf("S%d %-8s %.1f off  (GPIO%d, %.1f to %.1f)\r\n", i, kServoCfg[i].name, joint.angle,
                  kServoCfg[i].pin, minDeg_[i], maxDeg_[i]);
  }
}

void ServoJoints::printStatus() const {
  for (int i = 0; i < NUM_SERVOS; i++) {
    const ServoConfig &cfg = kServoCfg[i];
    Serial.printf("S%d %-8s %.1f%s  (GPIO%d, %.1f to %.1f)\r\n", i, cfg.name, joints_[i].angle,
                  joints_[i].powered ? "" : " off", cfg.pin, minDeg_[i], maxDeg_[i]);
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
    Joint &joint = joints_[i];
    if (joint.unsaved && joint.vel == 0 && joint.angle == joint.target &&
        now - joint.arrivedMs >= kSaveIdleMs) {
      save(i);
    }
  }
}

void ServoJoints::arrived(int n) {
  joints_[n].unsaved = true;
  joints_[n].arrivedMs = millis();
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

// One 20 ms step of a trapezoid profile: speed up at `accel`, cruise at `maxVel`, and slow down
// in time to stop on the target. Speed carries over when the target changes mid-move, so a
// stream of new targets (dragging in the app) gives one continuous motion, not stop-and-go.
void ServoJoints::ramp(int n) {
  Joint &joint = joints_[n];
  if (!joint.powered || (joint.angle == joint.target && joint.vel == 0)) {
    return;
  }

  const float dt = kUpdateMs / 1000.0f;
  float d = joint.target - joint.angle;
  float dvMax = joint.accel * dt;

  if (joint.stream) {
    // Streamed targets come every 20 ms, each a little further on. The joint moves at the
    // target's own speed (feed-forward) plus a correction proportional to the distance left
    // (time constant kStreamTau): it glides along with almost no lag instead of chasing points.
    // When the stream stops, the feed-forward drops out and the joint eases onto the last target.
    float ff = millis() - joint.streamMs <= kStreamHoldMs ? joint.ffVel : 0.0f;
    if (ff == 0 && fabsf(d) < 0.01f && fabsf(joint.vel) < 0.5f) {
      joint.vel = 0;
      write(n, joint.target);
      arrived(n);
      return;
    }
    float wanted = constrain(ff + d / kStreamTau, -joint.maxVel, joint.maxVel);
    joint.vel += constrain(wanted - joint.vel, -dvMax, dvMax);
    float next = joint.angle + joint.vel * dt;
    if (ff == 0 && ((d > 0 && next > joint.target) || (d < 0 && next < joint.target))) {
      // Stopping: never pass the last target. Land on it and save here: the next ramp() call
      // returns early (angle == target, vel == 0), so the check above would never run.
      joint.vel = 0;
      write(n, constrain(joint.target, minDeg_[n], maxDeg_[n]));
      arrived(n);
      return;
    }
    // Lead grows smoothly with the speed (full from kLeadFullVel): a joint whose speed passes
    // through zero (one joint turning round mid-line) no longer flips its pulse by 2 x deadband.
    float lead = deadband_[n] * constrain(ff / kLeadFullVel, -1.0f, 1.0f);
    write(n, constrain(next, minDeg_[n], maxDeg_[n]), lead);
    return;
  }

  if (fabsf(d) < 0.05f && fabsf(joint.vel) <= dvMax) {
    joint.vel = 0;
    write(n, joint.target);
    arrived(n);
    return;
  }

  float wanted = copysignf(fminf(joint.maxVel, sqrtf(2 * joint.accel * fabsf(d))), d);
  joint.vel += constrain(wanted - joint.vel, -dvMax, dvMax);
  float next = joint.angle + joint.vel * dt;

  if ((d > 0 && next >= joint.target) || (d < 0 && next <= joint.target)) {
    next = joint.target;
    joint.vel = 0;
  }
  write(n, next);
  if (next == joint.target && joint.vel == 0) {
    arrived(n);
  }
}

void ServoJoints::setCarry(bool on) {
  speedScale_ = on ? kCarryServoSpeed : 1.0f;
  for (int i = 0; i < NUM_SERVOS; i++) {
    Joint &joint = joints_[i];
    joint.maxVel = fminf(joint.maxVel, kServoCfg[i].speed * speedScale_);
    joint.accel = fminf(joint.accel, kServoCfg[i].accel * speedScale_);
  }
}

// ---- Hardware ----

void ServoJoints::write(int n, float deg, float extra) {
  const ServoConfig &cfg = kServoCfg[n];
  Joint &joint = joints_[n];
  joint.angle = deg;
  if (joint.vel != 0) {  // moving: a small alternating push keeps gears and pot from sticking
    joint.ditherUp = !joint.ditherUp;
    float share = constrain((kDitherZeroVel - fabsf(joint.vel)) / (kDitherZeroVel - kDitherFullVel), 0.0f, 1.0f);
    extra += (joint.ditherUp ? dither_[n] : -dither_[n]) * share;
  }
  // The extra never pushes past a joint limit (an angle already outside is left as it is).
  float out = constrain(deg + extra, min(deg, minDeg_[n]), max(deg, maxDeg_[n]));
  float us = armmath::servoPulseUs(constrain(out, 0.0f, 180.0f), cfg.minUs, cfg.maxUs);
  ledcWrite(cfg.pin, armmath::pulseToDuty(us, kPwmHz, kPwmBits));
}

void ServoJoints::save(int n) {
  joints_[n].unsaved = false;
  prefs_.putFloat(kSaveKey[n], joints_[n].angle);
}
