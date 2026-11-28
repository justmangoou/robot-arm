#include "suction.h"
#include "config.h"

void Suction::setup() {
  digitalWrite(PUMP_PIN, LOW);  // set the level before driving the pin
  pinMode(PUMP_PIN, OUTPUT);
}

void Suction::set(bool on) {
  on_ = on;
  digitalWrite(PUMP_PIN, on ? HIGH : LOW);
}
