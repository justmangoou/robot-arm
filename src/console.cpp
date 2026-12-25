#include "console.h"
#include "config.h"

// Reads exactly one number; rejects empty or trailing text so a typo never moves a joint.
static bool parseDeg(const char *text, float &deg) {
  char *end;
  deg = strtof(text, &end);
  if (end == text || !isfinite(deg)) {
    return false;
  }
  while (*end == ' ') {
    end++;
  }
  return *end == '\0';
}

// Reads a joint number: a whole number ending at a space or at the end of the line. "1.5" is
// rejected (sscanf "%d" would take the 1 and leave ".5" as the next number). p moves past it.
static bool takeJoint(const char *&p, int &n) {
  while (*p == ' ') {
    p++;
  }
  char *end;
  long v = strtol(p, &end, 10);
  if (end == p || (*end != ' ' && *end != '\0') || v < 0 || v >= NUM_SERVOS) {
    return false;
  }
  n = (int)v;
  p = end;
  return true;
}

// ---- Collecting a line ----

void Console::update() {
  while (Serial.available()) {
    char c = Serial.read();

    if (c == '\r' || c == '\n') {
      endLine();
    } else if (length_ >= sizeof(line_) - 1) {
      tooLong_ = true;
    } else if (length_ > 0 || c != ' ') {  // skip leading spaces
      line_[length_++] = c;
    }
  }
}

void Console::endLine() {
  while (length_ > 0 && line_[length_ - 1] == ' ') {
    length_--;
  }
  line_[length_] = '\0';

  if (tooLong_) {
    Serial.print("line too long\r\n");
  } else if (length_ > 0) {
    run(line_);
  }

  length_ = 0;
  tooLong_ = false;
}

// ---- Commands ----

void Console::run(char *command) {
  for (char *p = command; *p; p++) {
    *p = toupper(*p);
  }

  if (runWord(command) || runMove(command)) {
    return;
  }
  Serial.printf("unknown command '%s' (type ? for help)\r\n", command);
}

bool Console::runWord(const char *word) {
  auto is = [word](const char *name) {
    return strcmp(word, name) == 0;
  };

  if (is("?") || is("HELP")) {
    printHelp();
  } else if (is("H")) {
    base_.moveTo(0);
    servos_.goPose(ServoJoints::kHome);
  } else if (is("SETHOME")) {
    servos_.savePose(ServoJoints::kHome);
  } else if (is("REACH")) {
    servos_.goPose(ServoJoints::kReach);
  } else if (is("SETREACH")) {
    servos_.savePose(ServoJoints::kReach);
  } else if (is("X")) {
    base_.stop();
    servos_.stop();
    Serial.print("stop\r\n");
  } else if (is("U1") || is("U0")) {
    suction_.set(is("U1"));
    base_.setCarry(suction_.isOn());  // carrying: slower (config.h section 5)
    servos_.setCarry(suction_.isOn());
    Serial.printf("suction %s\r\n", suction_.isOn() ? "on" : "off");
  } else if (is("MIMIC 1") || is("MIMIC 0")) {
    master_.enable(is("MIMIC 1"));
  } else if (is("I2C")) {
    master_.scan();
  } else if (is("P")) {
    printStatus();
  } else if (is("Z")) {
    base_.setZero();
  } else if (is("BSCALE")) {
    base_.printScale();
  } else if (is("TUNE")) {
    servos_.printTune();
  } else if (is("DB")) {
    servos_.printDeadband();
  } else if (is("BSPEED")) {
    base_.printSpeed();
  } else if (is("BX")) {
    base_.stop();  // only the base: used when a turn button is released
  } else if (is("OFF")) {
    servos_.release(-1);
  } else {
    return false;
  }
  return true;
}

bool Console::runMove(const char *text) {
  float deg;

  // B <deg>
  if (text[0] == 'B' && parseDeg(text + 1, deg)) {
    base_.moveTo(deg);
    return true;
  }

  // BSCALE <k>: base step scale; BFIX <commanded> <real>: correct it from a test move
  if (strncmp(text, "BSCALE ", 7) == 0 && parseDeg(text + 7, deg)) {
    base_.setScale(deg);
    return true;
  }
  // DB <d>: all servos; DB <n> <d>: servo n only
  if (strncmp(text, "DB ", 3) == 0) {
    int n;
    const char *p = text + 3;
    if (takeJoint(p, n) && parseDeg(p, deg)) {  // "DB 1 0.5"
      servos_.setDeadband(n, deg);
      return true;
    }
    if (parseDeg(text + 3, deg)) {  // "DB 1.5" (or "DB 2"): every servo
      servos_.setDeadband(-1, deg);
      return true;
    }
    return false;
  }
  if (strncmp(text, "BSPEED ", 7) == 0 && parseDeg(text + 7, deg)) {
    base_.setSpeed(deg);
    return true;
  }
  if (strncmp(text, "BFIX ", 5) == 0) {
    float commanded, real;
    char extra;
    if (sscanf(text + 5, "%f %f %c", &commanded, &real, &extra) != 2) {
      return false;
    }
    base_.fixScale(commanded, real);
    return true;
  }

  // TUNE DITHER <n> <deg>, TUNE LEAD <n> <deg>: try smoothness settings, not saved
  if (strncmp(text, "TUNE ", 5) == 0) {
    const char *p = text + 5;
    int n;
    float d;
    if (strncmp(p, "DITHER ", 7) == 0 && takeJoint(p += 7, n) && parseDeg(p, d)) {
      servos_.tuneDither(n, d);
    } else if (strncmp(p, "LEAD ", 5) == 0 && takeJoint(p += 5, n) && parseDeg(p, d)) {
      servos_.tuneLead(n, d);
    } else {
      return false;
    }
    servos_.printTune();
    return true;
  }

  // OFF <n>: servo n goes limp
  if (strncmp(text, "OFF ", 4) == 0) {
    int n;
    const char *p = text + 4;
    if (!takeJoint(p, n) || *p != '\0') {
      return false;
    }
    servos_.release(n);
    return true;
  }
  // SETHOME <n> <deg> / SETREACH <n> <deg>: one joint of that pose
  bool setHome = strncmp(text, "SETHOME ", 8) == 0;
  if (setHome || strncmp(text, "SETREACH ", 9) == 0) {
    int n;
    float d;
    const char *p = text + (setHome ? 8 : 9);
    if (!takeJoint(p, n) || !parseDeg(p, d)) {
      return false;
    }
    servos_.setPoseJoint(setHome ? ServoJoints::kHome : ServoJoints::kReach, n, d);
    return true;
  }

  // LIM <n> <min> <max>: servo limits, saved in flash
  if (strncmp(text, "LIM ", 4) == 0) {
    int n;
    float lo, hi;
    char extra;
    const char *p = text + 4;
    if (!takeJoint(p, n) || sscanf(p, "%f %f %c", &lo, &hi, &extra) != 2) {
      return false;
    }
    if (!servos_.setLimits(n, lo, hi)) {
      Serial.print("limits must be 0 <= min < max <= 180\r\n");
    }
    return true;
  }

  // J <s0> [s1] [s2] [s3]: several servos at once, arriving together; '*' leaves one alone
  // JS <s0> [s1] [s2] [s3]: same, for a stream of targets (no sync, no reply); each may be
  //   written deg:vel, vel = how fast that target is moving in deg/s
  bool stream = strncmp(text, "JS ", 3) == 0;
  if ((text[0] == 'J' && text[1] == ' ') || stream) {
    float degs[NUM_SERVOS] = {};
    float vels[NUM_SERVOS] = {};
    bool has[NUM_SERVOS] = {};
    const char *p = text + (stream ? 2 : 1);
    int count = 0;
    while (*p) {
      while (*p == ' ') {
        p++;
      }
      if (!*p) {
        break;
      }
      if (count >= NUM_SERVOS) {
        return false;
      }
      if (*p == '*') {
        p++;
      } else {
        char *end;
        degs[count] = strtof(p, &end);
        if (end == p || !isfinite(degs[count])) {
          return false;
        }
        if (stream && *end == ':') {
          const char *v = end + 1;
          vels[count] = strtof(v, &end);
          if (end == v || !isfinite(vels[count])) {
            return false;
          }
        }
        if (*end != ' ' && *end != '\0') {
          return false;
        }
        has[count] = true;
        p = end;
      }
      count++;
    }
    if (count == 0) {
      return false;
    }
    if (stream) {
      servos_.streamTo(degs, has, vels);
    } else {
      servos_.moveMany(degs, has);
    }
    return true;
  }

  // S<n> <deg>
  if (text[0] == 'S') {
    int n = text[1] - '0';
    if (n >= 0 && n < NUM_SERVOS && text[2] == ' ' && parseDeg(text + 3, deg)) {
      servos_.moveTo(n, deg);
      return true;
    }
  }
  return false;
}

// ---- Reports ----

void Console::printStatus() {
  base_.printStatus();
  servos_.printStatus();
  Serial.printf("suction   %s\r\n", suction_.isOn() ? "on" : "off");
}

void Console::printHelp() const {
  Serial.printf("Move\r\n  B <deg>    base %.0f to %.0f\r\n", kBaseMinDeg, kBaseMaxDeg);
  for (int i = 0; i < NUM_SERVOS; i++) {
    servos_.printLimits(i);
  }
  Serial.print(
      "  J a b c d  servos S0..S3 together, * = leave alone\r\n"
      "  JS a b c d same, streamed (gamepad): no sync, no reply; a:v = speed v\r\n"
      "  U1 / U0    suction on / off\r\n"
      "  H          home (arm straight up)\r\n"
      "  REACH      reach pose (stretched out flat)\r\n"
      "  X          stop\r\n"
      "Master arm\r\n"
      "  MIMIC 1/0  start / stop sending \"A j1 j2 j3 j4 j5 sw vref\" (raw ADC) every 20 ms\r\n"
      "  I2C        list the I2C addresses that answer (should be 0x48 0x49)\r\n"
      "Servo setup\r\n"
      "  SETHOME    servo positions now become home\r\n"
      "  SETREACH   servo positions now become the reach pose\r\n"
      "  SETHOME n d  home angle of servo n only (same for SETREACH)\r\n"
      "  LIM n a b  servo n limits a to b deg (0..180)\r\n"
      "  OFF [n]    servo n (or all) limp: no pulses until its next move\r\n"
      "  DB [n] d   set the deadband help for slow moves, servo n or all (0..2 deg)\r\n"
      "  TUNE       smoothness: TUNE DITHER n d, TUNE LEAD n d (not saved)\r\n"
      "Info\r\n"
      "  P          positions\r\n"
      "Base setup\r\n"
      "  BFIX c r   base turned r deg when told c: fix the step scale\r\n"
      "  BSCALE [k] show or set the base step scale\r\n"
      "  BSPEED [v] show or set the base speed, deg/s\r\n"
      "  BX         stop the base only\r\n"
      "  Z          this position is 0 (saved)\r\n");
}
