// The arm's calculations: angles, encoder counts, stepper steps and servo pulses.
// Plain C++ with no hardware access, so it can be tested on a PC.
#pragma once
#include <stdint.h>

namespace armmath {

constexpr int kEncoderCountsPerRev = 4096;  // AS5600: 12 bit

// ---- Angles ----

// Same direction written as -180..180, e.g. 358 -> -2. Used to take the short way round.
float wrapDeg(float deg);

// Shortest angle from one raw encoder reading to another.
float degBetweenCounts(uint16_t fromCount, uint16_t toCount);

// Moves current towards target by at most maxStep, landing exactly on target.
float stepTowards(float current, float target, float maxStep);

// ---- Stepper ----

// Motor steps for one degree of joint movement.
constexpr float stepsPerDeg(float motorStepsPerRev, float microsteps, float gearRatio) {
  return motorStepsPerRev * microsteps * gearRatio / 360.0f;
}

long degToSteps(float deg, float stepsPerDeg);
float stepsToDeg(long steps, float stepsPerDeg);

// ---- Servo ----

// Pulse width for an angle; minUs is the pulse at 0 deg and maxUs at 180 deg.
float servoPulseUs(float deg, uint16_t minUs, uint16_t maxUs);

// PWM duty value that produces a pulse of this width.
uint32_t pulseToDuty(float us, uint32_t pwmHz, uint8_t pwmBits);

}  // namespace armmath
