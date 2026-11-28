// Robot arm firmware: closed-loop stepper base, four servo joints, suction gripper.
#include <Arduino.h>
#include "base_axis.h"
#include "console.h"
#include "servo_joints.h"
#include "suction.h"

static BaseAxis base;
static ServoJoints servos;
static Suction suction;
static Console console(base, servos, suction);

void setup() {
  suction.setup();  // first, so the pump stays off

  Serial.begin(115200);
  // Give up on USB output after 20 ms. Not 0: in this Arduino core 0 can wait forever.
  Serial.setTxTimeoutMs(20);

  servos.setup();
  base.setup();

  Serial.print("Robot arm ready. Type ? for commands.\r\n");
}

void loop() {
  console.update();
  base.update();
  servos.update();
}
