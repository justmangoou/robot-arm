#include "master_pots.h"
#include <Wire.h>

// ADS1115 registers and the config word for one single-shot reading (datasheet table 8):
// OS = start, MUX = per channel (kMasterChannels), PGA = +-4.096 V (3.3 V fits), single-shot,
// 475 SPS, no comparator.
// 475 SPS instead of 860: the ADC averages over a longer time, so less noise (22/12); 7 channels
// still fit in one 20 ms report.
static constexpr uint8_t kRegResult = 0x00;
static constexpr uint8_t kRegConfig = 0x01;
static constexpr uint16_t kCfgBase = 0x8000 | 0x0200 | 0x0100 | 0x00C0 | 0x0003;

static int moduleIndex(uint8_t addr) {
  return addr == 0x49 ? 1 : 0;
}

static bool answers(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

// Module #1 did not answer where it was: look for it at each address its ADDR pin can give.
// Address-only transactions, ~30 us each; at most once per kMasterErrorMs.
void MasterPots::findModule1() {
  uint32_t now = millis();
  if (now - lastFindMs_ < kMasterErrorMs) {
    return;
  }
  lastFindMs_ = now;
  for (uint8_t a : kMasterAltAddr) {
    if (answers(a)) {
      if (a != addr1_) {
        addr1_ = a;
        Serial.printf("A ADDR1 0x%02X\r\n", a);
      }
      return;
    }
  }
}

void MasterPots::setup() {
  // The bus is only started on the first MIMIC 1, so GPIO6/7 stay untouched otherwise.
}

// Frees a bus that an ADS1115 is holding. When the ESP32 resets in the middle of a read (opening
// the serial port can reset it), the ADS is still powered from 3V3 and may keep driving SDA low,
// waiting for clock pulses that never come: then no module answers at all, and resetting the
// ESP32 does not help. Clock SCL until SDA is let go (at most 9 bits), then send a STOP.
// Both lines use the ESP32's own pull-ups too, so a line with nothing on it does not read as low.
// Says something only if the bus was stuck, or still is (a short to GND, a module without 3V3).
bool MasterPots::recoverBus() {
  endWire();
  constexpr uint8_t kOpenDrainPullup = OUTPUT_OPEN_DRAIN | PULLUP;
  pinMode(MASTER_SDA_PIN, INPUT_PULLUP);
  pinMode(MASTER_SCL_PIN, kOpenDrainPullup);
  digitalWrite(MASTER_SCL_PIN, HIGH);
  delayMicroseconds(20);
  bool wasStuck = digitalRead(MASTER_SDA_PIN) == LOW;
  for (int i = 0; i < 9 && digitalRead(MASTER_SDA_PIN) == LOW; i++) {
    digitalWrite(MASTER_SCL_PIN, LOW);
    delayMicroseconds(10);
    digitalWrite(MASTER_SCL_PIN, HIGH);
    delayMicroseconds(10);
  }
  // STOP: SDA goes high while SCL is high
  pinMode(MASTER_SDA_PIN, kOpenDrainPullup);
  digitalWrite(MASTER_SDA_PIN, LOW);
  delayMicroseconds(10);
  digitalWrite(MASTER_SCL_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(MASTER_SDA_PIN, HIGH);
  delayMicroseconds(20);
  bool sdaFree = digitalRead(MASTER_SDA_PIN) == HIGH;
  bool sclFree = digitalRead(MASTER_SCL_PIN) == HIGH;
  if (wasStuck || !sdaFree || !sclFree) {
    Serial.printf("I2C bus %s (SDA %s, SCL %s)\r\n", sdaFree && sclFree ? "freed" : "STILL STUCK",
                  sdaFree ? "high" : "LOW", sclFree ? "high" : "LOW");
  }
  return sdaFree && sclFree;
}

void MasterPots::endWire() {
  if (wireStarted_) {
    Wire.end();
    wireStarted_ = false;
  }
}

void MasterPots::beginWire() {
  if (!wireStarted_) {
    Wire.begin(MASTER_SDA_PIN, MASTER_SCL_PIN, kMasterI2cHz);
    Wire.setTimeOut(kMasterI2cTimeoutMs);
    wireStarted_ = true;
  }
}

// First use of the bus: free it first, in case a module was left mid-read before a reset.
void MasterPots::startWire() {
  if (!wireStarted_) {
    recoverBus();
    beginWire();
  }
}

// Reads one bus line three ways to tell a fault apart:
//   "ok"       high even with the ESP32's pull-down on: the module's pull-up (to its VDD) is there
//   "open"     follows the ESP32's own pull: nothing on the wire (broken wire / wrong pin)
//   "LOW"      low even with the ESP32's pull-up: shorted to GND, or the module has no 3V3
static const char *probeLine(uint8_t pin) {
  pinMode(pin, INPUT_PULLDOWN);
  delayMicroseconds(200);
  bool downHigh = digitalRead(pin) == HIGH;
  pinMode(pin, INPUT_PULLUP);
  delayMicroseconds(200);
  bool upHigh = digitalRead(pin) == HIGH;
  pinMode(pin, INPUT);
  return downHigh ? "ok" : (upHigh ? "open" : "LOW");
}

void MasterPots::scan() {
  endWire();
  Serial.printf("I2C lines: SDA(GPIO%d) %s, SCL(GPIO%d) %s\r\n", MASTER_SDA_PIN, probeLine(MASTER_SDA_PIN),
                MASTER_SCL_PIN, probeLine(MASTER_SCL_PIN));
  recoverBus();  // always: a scan is what you run when nothing answers
  beginWire();
  Serial.print("I2C");
  int found = 0;
  for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.printf(" 0x%02X", addr);
      found++;
    }
  }
  Serial.print(found ? "\r\n" : " NONE\r\n");
  lastFindMs_ = millis() - kMasterErrorMs;
  findModule1();
  step_ = Step::kStart;  // a reading in progress was interrupted: start that channel again
}

void MasterPots::enable(bool on) {
  if (on) {
    startWire();
    lastFindMs_ = millis() - kMasterErrorMs;
    findModule1();
  }
  on_ = on;
  step_ = Step::kStart;
  index_ = 0;
  lastReportMs_ = millis();
  lastGoodMs_ = lastRecoverMs_ = millis();
  for (int i = 0; i < kMasterNumChannels; i++) {
    valid_[i] = false;
  }
  for (int m = 0; m < 2; m++) {
    everErrored_[m] = false;
  }
  Serial.print(on ? "mimic on\r\n" : "mimic off\r\n");
}

void MasterPots::update() {
  if (!on_) {
    return;
  }
  // Nothing read for a while: a module may be holding the bus (see recoverBus). Free it, at most
  // once per kMasterErrorMs; it takes well under a millisecond, so the stepper hardly notices.
  uint32_t now = millis();
  if (now - lastGoodMs_ >= kMasterErrorMs && now - lastRecoverMs_ >= kMasterErrorMs) {
    lastRecoverMs_ = now;
    recoverBus();
    beginWire();
    step_ = Step::kStart;
    return;
  }

  const MasterChannel &ch = kMasterChannels[index_];
  switch (step_) {
    case Step::kStart:
      if (startConversion(ch)) {
        startUs_ = micros();
        step_ = Step::kWait;
      } else {
        fail(addrOf(ch));
      }
      break;

    case Step::kWait:  // no bus traffic while the ADC converts
      if (micros() - startUs_ >= kMasterConvUs) {
        step_ = Step::kPoint;
      }
      break;

    case Step::kPoint:
      if (pointAtResult(addrOf(ch))) {
        step_ = Step::kRead;
      } else {
        fail(addrOf(ch));
      }
      break;

    case Step::kRead: {
      int16_t value;
      if (readResult(addrOf(ch), value)) {
        if (ch.mux == kDiffA0A1 && value < 0) {
          value = 0;  // wiper a hair below the pot's GND: 0, so it never looks like "-1 = failed"
        }
        counts_[index_] = value;
        valid_[index_] = true;
        lastGoodMs_ = millis();
        nextChannel();
      } else {
        fail(addrOf(ch));
      }
      break;
    }
  }

  if (millis() - lastReportMs_ >= kMasterReportMs) {
    lastReportMs_ += kMasterReportMs;
    if (millis() - lastReportMs_ >= kMasterReportMs) {
      lastReportMs_ = millis();  // fell behind (USB busy): do not send a burst to catch up
    }
    report();
  }
}

bool MasterPots::startConversion(const MasterChannel &ch) {
  uint16_t cfg = kCfgBase | (uint16_t)((ch.mux & 0x07) << 12);
  Wire.beginTransmission(addrOf(ch));
  Wire.write(kRegConfig);
  Wire.write((uint8_t)(cfg >> 8));
  Wire.write((uint8_t)(cfg & 0xFF));
  return Wire.endTransmission() == 0;
}

bool MasterPots::pointAtResult(uint8_t addr) {
  Wire.beginTransmission(addr);
  Wire.write(kRegResult);
  return Wire.endTransmission() == 0;
}

bool MasterPots::readResult(uint8_t addr, int16_t &value) {
  if (Wire.requestFrom(addr, (uint8_t)2) != 2) {
    return false;
  }
  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  value = (int16_t)((hi << 8) | lo);
  return true;
}

// A module did not answer: mark its reading bad, say so at most once per kMasterErrorMs, and
// carry on with the next channel. Nothing hangs, nothing resets; the next pass tries again.
void MasterPots::fail(uint8_t addr) {
  valid_[index_] = false;
  int m = moduleIndex(addr);
  uint32_t now = millis();
  if (!everErrored_[m] || now - lastErrorMs_[m] >= kMasterErrorMs) {
    everErrored_[m] = true;
    lastErrorMs_[m] = now;
    Serial.printf("A ERR 0x%02X\r\n", addr);
  }
  if (m == 0) {
    findModule1();
  }
  nextChannel();
}

void MasterPots::nextChannel() {
  index_ = (index_ + 1) % kMasterNumChannels;
  step_ = Step::kStart;
}

// "A j1 j2 j3 j4 j5 sw vref": raw counts (+-32767 at +-4.096 V), -1 = that channel failed.
// j1 is differential (>= 0), vref is the base pot's span, negative (see kMasterChannels).
// Nothing is sent while every channel has failed (the A ERR lines say why).
void MasterPots::report() {
  bool any = false;
  for (int i = 0; i < kMasterNumChannels; i++) {
    any = any || valid_[i];
  }
  if (!any) {
    return;
  }
  char text[80];
  int len = snprintf(text, sizeof(text), "A");
  for (int i = 0; i < kMasterNumChannels; i++) {
    len += snprintf(text + len, sizeof(text) - len, " %d", valid_[i] ? (int)counts_[i] : -1);
  }
  snprintf(text + len, sizeof(text) - len, "\r\n");
  Serial.print(text);
}
