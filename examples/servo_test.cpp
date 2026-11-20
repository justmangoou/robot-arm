// Servo bench test: smoothly sweeps each servo min <-> max within its config.h limits, one at a time.
#include <Arduino.h>
#include <ESP32Servo.h>
#include "config.h"

static Servo servos[NUM_SERVOS];

void setup()
{
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);  // never block on USB serial if nobody is reading
  delay(500);
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  for (int i = 0; i < NUM_SERVOS; i++) {
    servos[i].setPeriodHertz(50);
    int ch = servos[i].attach(kServoCfg[i].pin, 500, 2500);
    Serial.printf("servo %d GPIO%d attach -> channel %d (%s)\r\n", i, kServoCfg[i].pin, ch,
                  servos[i].attached() ? "ok" : "FAILED");
  }
}

static void writeDeg(int i, float deg)
{
  float d = constrain(deg, kServoCfg[i].minDeg, kServoCfg[i].maxDeg);
  servos[i].writeMicroseconds(kServoCfg[i].minUs + (int)((kServoCfg[i].maxUs - kServoCfg[i].minUs) * d / 180.0f));
}

static void sweep(int i, float from, float to)
{
  float step = (to > from) ? 1.0f : -1.0f;
  for (float d = from; (to > from) ? d <= to : d >= to; d += step) {
    writeDeg(i, d);
    delay(60);
  }
}

void loop()
{
  for (int i = 0; i < NUM_SERVOS; i++) {
    float lo = kServoCfg[i].minDeg, hi = kServoCfg[i].maxDeg;
    Serial.printf("servo %d sweep %.1f <-> %.1f\r\n", i, lo, hi);
    writeDeg(i, lo); delay(800);          // go to start
    for (int n = 0; n < 2; n++) { sweep(i, lo, hi); sweep(i, hi, lo); }
    sweep(i, lo, kServoHomeDeg[i]);
  }
  Serial.println("--- cycle done ---");
}
