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
  // I2C command: list every address that answers on GPIO6/7 ("I2C 0x48 0x49" or "I2C NONE").
  // Blocks for ~30 ms (112 addresses), so it only runs when typed, never at start-up.
  void scan();

 private:
  enum class Step { kStart, kWait, kPoint, kRead };

  void startWire();  // recoverBus() + beginWire(), only if not started yet
  void beginWire();
  void endWire();
  bool recoverBus();
  bool startConversion(const MasterChannel &ch);
  bool pointAtResult(uint8_t addr);
  bool readResult(uint8_t addr, int16_t &value);
  void fail(uint8_t addr);
  uint8_t addrOf(const MasterChannel &ch) const { return ch.addr == 0x48 ? addr1_ : ch.addr; }
  void findModule1();
  void nextChannel();
  void report();

  bool on_ = false;
  bool wireStarted_ = false;
  Step step_ = Step::kStart;
  int index_ = 0;
  uint32_t startUs_ = 0;
  uint32_t lastReportMs_ = 0;
  uint32_t lastGoodMs_ = 0;     // last channel read without error
  uint32_t lastRecoverMs_ = 0;  // last bus recovery while MIMIC is on
  int16_t counts_[kMasterNumChannels] = {};
  bool valid_[kMasterNumChannels] = {};
  uint32_t lastErrorMs_[2] = {};  // per module, 0x48 and 0x49
  bool everErrored_[2] = {};
  uint8_t addr1_ = 0x48;          // where module #1 answers (kMasterAltAddr)
  uint32_t lastFindMs_ = 0;
};
