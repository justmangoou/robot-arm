// Line-based serial commands. Never blocks, so motion continues while you type.
#pragma once
#include <Arduino.h>
#include "base_axis.h"
#include "master_pots.h"
#include "servo_joints.h"
#include "suction.h"

class Console {
 public:
  Console(BaseAxis &base, ServoJoints &servos, Suction &suction, MasterPots &master)
      : base_(base), servos_(servos), suction_(suction), master_(master) {}

  void update();  // call every loop

 private:
  void endLine();
  void run(char *command);
  bool runWord(const char *word);  // commands without a number; false if not one
  bool runMove(const char *text);  // B <deg> and S<n> <deg>; false if not one
  void printStatus();
  void printHelp() const;

  BaseAxis &base_;
  ServoJoints &servos_;
  Suction &suction_;
  MasterPots &master_;

  char line_[96] = {};  // room for "JS a:v b:v c:v d:v" with speeds
  size_t length_ = 0;
  bool tooLong_ = false;
};
