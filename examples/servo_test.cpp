// Servo bench test: sweeps J2 (servo 0, shoulder) non-stop between its config.h limits.
#include <Arduino.h>
#include <ESP32Servo.h>
#include "config.h"

static const ServoConfig &kJ2 = kServoCfg[0];
static Servo servo;

void setup() {
  Serial.begin(115200);
  // Give up on USB output after 20 ms. Not 0: in this Arduino core 0 can wait forever.
  Serial.setTxTimeoutMs(20);
  delay(500);
  ESP32PWM::allocateTimer(0);
  servo.setPeriodHertz(50);
  servo.attach(kJ2.pin, kJ2.minUs, kJ2.maxUs);
}

static void writeDeg(float deg) {
  servo.writeMicroseconds(kJ2.minUs + (int)((kJ2.maxUs - kJ2.minUs) * deg / 180.0f));
}

static void sweep(float from, float to) {
  Serial.printf("J2 GPIO%d: %.1f -> %.1f\r\n", kJ2.pin, from, to);
  float step = (to > from) ? 1.0f : -1.0f;
  for (float d = from; (to > from) ? d < to : d > to; d += step) {
    writeDeg(d);
    delay(20);
  }
  writeDeg(to);
  delay(300);
}

void loop() {
  sweep(kJ2.minDeg, kJ2.maxDeg);
  sweep(kJ2.maxDeg, kJ2.minDeg);
}
