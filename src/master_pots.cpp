#include "master_pots.h"
#include <Wire.h>

// ADS1115 registers and the config word for one single-shot reading (datasheet table 8):
// OS = start, MUX = AINx vs GND, PGA = +-4.096 V (3.3 V fits), single-shot, 860 SPS, no comparator.
static constexpr uint8_t kRegResult = 0x00;
static constexpr uint8_t kRegConfig = 0x01;
static constexpr uint16_t kCfgBase = 0x8000 | 0x0200 | 0x0100 | 0x00E0 | 0x0003;

static int moduleIndex(uint8_t addr) {
  return addr == 0x48 ? 0 : 1;
}

void MasterPots::setup() {
  // The bus is only started on the first MIMIC 1, so GPIO6/7 stay untouched otherwise.
}

void MasterPots::startWire() {
  if (!wireStarted_) {
    Wire.begin(MASTER_SDA_PIN, MASTER_SCL_PIN, kMasterI2cHz);
    Wire.setTimeOut(kMasterI2cTimeoutMs);
    wireStarted_ = true;
  }
}

void MasterPots::scan() {
  startWire();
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
  step_ = Step::kStart;  // a reading in progress was interrupted: start that channel again
}

void MasterPots::enable(bool on) {
  if (on) {
    startWire();
  }
  on_ = on;
  step_ = Step::kStart;
  index_ = 0;
  lastReportMs_ = millis();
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

  const MasterChannel &ch = kMasterChannels[index_];
  switch (step_) {
    case Step::kStart:
      if (startConversion(ch)) {
        startUs_ = micros();
        step_ = Step::kWait;
      } else {
        fail(ch.addr);
      }
      break;

    case Step::kWait:  // no bus traffic while the ADC converts
      if (micros() - startUs_ >= kMasterConvUs) {
        step_ = Step::kPoint;
      }
      break;

    case Step::kPoint:
      if (pointAtResult(ch.addr)) {
        step_ = Step::kRead;
      } else {
        fail(ch.addr);
      }
      break;

    case Step::kRead: {
      int16_t value;
      if (readResult(ch.addr, value)) {
        counts_[index_] = value;
        valid_[index_] = true;
        nextChannel();
      } else {
        fail(ch.addr);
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
  uint16_t cfg = kCfgBase | (uint16_t)((4 + ch.channel) << 12);
  Wire.beginTransmission(ch.addr);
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
  nextChannel();
}

void MasterPots::nextChannel() {
  index_ = (index_ + 1) % kMasterNumChannels;
  step_ = Step::kStart;
}

// "A j1 j2 j3 j4 j5 sw vref": raw counts (0..32767 at +-4.096 V), -1 = that channel failed.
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
