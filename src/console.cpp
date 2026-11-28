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
    servos_.home();
  } else if (is("X")) {
    base_.stop();
    servos_.stop();
    Serial.print("stop\r\n");
  } else if (is("U1") || is("U0")) {
    suction_.set(is("U1"));
    Serial.printf("suction %s\r\n", suction_.isOn() ? "on" : "off");
  } else if (is("P")) {
    printStatus();
  } else if (is("E")) {
    base_.printEncoder();
  } else if (is("Z")) {
    base_.setZero();
  } else if (is("CAL")) {
    base_.calibrate();
  } else if (is("CLEAR")) {
    base_.clearFault();
  } else if (is("FORGET")) {
    base_.forgetCalibration();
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
    const ServoConfig &cfg = kServoCfg[i];
    Serial.printf("  S%d <deg>   %s %.1f to %.1f\r\n", i, cfg.name, cfg.minDeg, cfg.maxDeg);
  }
  Serial.print(
      "  U1 / U0    suction on / off\r\n"
      "  H          home\r\n"
      "  X          stop\r\n"
      "Info\r\n"
      "  P          positions\r\n"
      "  E          encoder and magnet\r\n"
      "Base setup\r\n"
      "  CAL        calibrate encoder (moves the base)\r\n"
      "  Z          this position is 0\r\n"
      "  CLEAR      clear a fault\r\n"
      "  FORGET     erase calibration\r\n");
}
