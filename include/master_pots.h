// Master arm reader: 2 x ADS1115 on I2C, raw counts sent to the PC app as "A ..." lines.
// Never blocks: each loop() pass does at most one short I2C transaction.
#pragma once
#include <Arduino.h>
#include "config.h"

class MasterPots {
 public:
  void setup();
  void update();  // call every loop
  void enable(bool on);
  bool enabled() const { return on_; }

 private:
  enum class Step { kStart, kWait, kPoint, kRead };

  bool startConversion(const MasterChannel &ch);
  bool pointAtResult(uint8_t addr);
  bool readResult(uint8_t addr, int16_t &value);
  void fail(uint8_t addr);
  void nextChannel();
  void report();

  bool on_ = false;
  bool wireStarted_ = false;
  Step step_ = Step::kStart;
  int index_ = 0;
  uint32_t startUs_ = 0;
  uint32_t lastReportMs_ = 0;
  int16_t counts_[kMasterNumChannels] = {};
  bool valid_[kMasterNumChannels] = {};
  uint32_t lastErrorMs_[2] = {};  // per module, 0x48 and 0x49
  bool everErrored_[2] = {};
};
