#include <Arduino.h>
#include <Wire.h>
#include <ESP32Servo.h>
#include <AccelStepper.h>
#include <AS5600.h>
#include "config.h"

static Servo servos[NUM_SERVOS];
static float servoAngle[NUM_SERVOS];
static AccelStepper base(AccelStepper::DRIVER, STEPPER_STEP_PIN, STEPPER_DIR_PIN);
static AS5600 encoder;

static bool sweepEnabled = true;       // a serial B command turns the sweep off
static bool servoSweepEnabled = true;  // a serial S command turns it off

static void setServo(int n, float deg)
{
  deg = constrain(deg, kServoCfg[n].minDeg, kServoCfg[n].maxDeg);
  servoAngle[n] = deg;
  const ServoConfig &c = kServoCfg[n];
  servos[n].writeMicroseconds((int)(c.minUs + (c.maxUs - c.minUs) * deg / 180.0f + 0.5f));
}

static bool autoPrint = true;  // a serial P command toggles the periodic position print

static void printPositions()
{
  Serial.printf("POS S0=%.1f S1=%.1f S2=%.1f S3=%.1f B=%.1f\r\n", servoAngle[0], servoAngle[1],
                servoAngle[2], servoAngle[3], base.currentPosition() / kStepsPerDeg);
}

static void printUpdate()
{
  static uint32_t lastMs = 0;
  if (!autoPrint || millis() - lastMs < 500) return;
  lastMs = millis();
  printPositions();
}

/* Commands: "B<deg>" base, "S<0-3> <deg>" servo, "A" read encoder, "P" toggle position print,
 * e.g. "B90", "S1 45" */
static void handleLine()
{
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;

  char cmd = toupper(line[0]);
  if (cmd == 'B') {
    sweepEnabled = false;
    base.moveTo((long)(line.substring(1).toFloat() * kStepsPerDeg));
  } else if (cmd == 'A') {
    if (encoder.isConnected()) Serial.printf("A=%.1f\r\n", encoder.readAngle() * AS5600_RAW_TO_DEGREES);
    else Serial.print("A=ERR\r\n");
    Serial.printf("B=%.1f\r\n", base.currentPosition() / kStepsPerDeg);
  } else if (cmd == 'P') {
    autoPrint = !autoPrint;
  } else if (cmd == 'S') {
    servoSweepEnabled = false;
    int sp = line.indexOf(' ');
    if (sp > 0) {
      int n = line.substring(1, sp).toInt();
      if (n >= 0 && n < NUM_SERVOS) setServo(n, line.substring(sp + 1).toFloat());
    }
  }
  Serial.print("OK\r\n");
}

/* Demo: bounce the base between -kSweepDeg and +kSweepDeg. */
static void sweepUpdate()
{
  static int dir = -1;
  if (!sweepEnabled || base.distanceToGo() != 0) return;
  dir = -dir;
  base.moveTo((long)(dir * kSweepDeg * kStepsPerDeg));
}

/* Demo: each servo bounces between its own min and max, independently. */
static void servoSweepUpdate()
{
  static const float kSpeed[NUM_SERVOS] = {1.0f, 3.0f, 1.0f, 1.0f};
  static uint32_t lastMs = 0;
  static int8_t dir[NUM_SERVOS] = {1, 1, 1, 1};
  if (!servoSweepEnabled || millis() - lastMs < 20) return;
  lastMs = millis();

  for (int i = 0; i < NUM_SERVOS; i++) {
    float a = servoAngle[i] + dir[i] * kSpeed[i];
    if (a >= kServoCfg[i].maxDeg) { a = kServoCfg[i].maxDeg; dir[i] = -1; }
    if (a <= kServoCfg[i].minDeg) { a = kServoCfg[i].minDeg; dir[i] = 1; }
    setServo(i, a);
  }
}

void setup()
{
  Serial.begin(115200);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  for (int i = 0; i < NUM_SERVOS; i++) {
    servos[i].setPeriodHertz(50);
    servos[i].attach(kServoCfg[i].pin, kServoCfg[i].minUs, kServoCfg[i].maxUs);
    setServo(i, kServoHomeDeg[i]);
  }

  base.setEnablePin(STEPPER_EN_PIN);
  base.setPinsInverted(false, false, true);  // EN is active low
  base.setMaxSpeed(kMaxSpeed);
  base.setAcceleration(kAccel);
  base.enableOutputs();

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, 400000);
  encoder.begin();
  if (!encoder.isConnected()) Serial.print("AS5600 not found\r\n");

  Serial.print("Robot arm ready, sweeping. Commands: B<deg> (stops sweep), S<0-3> <deg>, A, P (toggle position print)\r\n");
}

void loop()
{
  handleLine();
  sweepUpdate();
  servoSweepUpdate();
  printUpdate();
  base.run();
}
