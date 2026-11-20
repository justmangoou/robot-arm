// Raw 50 Hz PWM test (no servo library): all four servos swing 60 <-> 120 deg together.
#include <Arduino.h>
#include "config.h"

static const uint8_t pins[4] = {0, 1, 3, 4};
static const int kBits = 14;

static void setUs(int ch, int us) {
  ledcWrite(ch, (uint32_t)((uint64_t)us * 50 * (1 << kBits) / 1000000));
}

void setup() {
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);
  for (int i = 0; i < 4; i++) {
    double f = ledcSetup(i, 50, kBits);
    ledcAttachPin(pins[i], i);
    Serial.printf("GPIO%d ch%d freq=%.0f\r\n", pins[i], i, f);
  }
}

void loop() {
  for (int us = 1166; us <= 1833; us += 10) { for (int i = 0; i < 4; i++) setUs(i, us); delay(20); }
  for (int us = 1833; us >= 1166; us -= 10) { for (int i = 0; i < 4; i++) setUs(i, us); delay(20); }
}
