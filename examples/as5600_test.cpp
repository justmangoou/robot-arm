// AS5600 bench test: I2C scan, magnet status, and live angle readout.
#include <Arduino.h>
#include <Wire.h>
#include <AS5600.h>
#include "config.h"

static AS5600 encoder;

void setup() {
  Serial.begin(115200);
  delay(2000);  // give USB-CDC time to enumerate
  Serial.printf("AS5600 test  SDA=%d SCL=%d\r\n", I2C_SDA_PIN, I2C_SCL_PIN);

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, 400000);

  Serial.print("I2C scan:");
  int found = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf(" 0x%02X", a);
      found++;
    }
  }
  Serial.println(found ? "" : " nothing found - check wiring/pull-ups");

  encoder.begin();
  Serial.printf("AS5600 (0x36) connected: %s\r\n", encoder.isConnected() ? "YES" : "NO");
}

void loop() {
  static uint32_t lastMs = 0;
  if (millis() - lastMs < 200) {
    return;
  }
  lastMs = millis();

  if (!encoder.isConnected()) {
    Serial.print("not connected\r\n");
    return;
  }

  const char *mag = encoder.magnetTooStrong()  ? "TOO STRONG"
                    : encoder.magnetTooWeak()  ? "TOO WEAK"
                    : encoder.magnetDetected() ? "ok"
                                               : "NOT DETECTED";
  uint16_t raw = encoder.rawAngle();
  Serial.printf("raw=%4u  deg=%6.1f  magnet=%s  agc=%u\r\n", raw, raw * AS5600_RAW_TO_DEGREES, mag,
                encoder.readAGC());
}
