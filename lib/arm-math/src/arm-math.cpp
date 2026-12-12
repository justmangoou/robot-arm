#include "arm-math.h"
#include <math.h>

namespace armmath {

float wrapDeg(float deg) {
  return remainderf(deg, 360.0f);  // subtracts the nearest whole number of turns
}

float stepTowards(float current, float target, float maxStep) {
  float remaining = target - current;
  if (fabsf(remaining) <= maxStep) {
    return target;
  }
  return current + (remaining > 0 ? maxStep : -maxStep);
}

long degToSteps(float deg, float stepsPerDeg) {
  return lroundf(deg * stepsPerDeg);
}

float stepsToDeg(long steps, float stepsPerDeg) {
  return steps / stepsPerDeg;
}

float servoPulseUs(float deg, uint16_t minUs, uint16_t maxUs) {
  return minUs + (maxUs - minUs) * deg / 180.0f;
}

uint32_t pulseToDuty(float us, uint32_t pwmHz, uint8_t pwmBits) {
  return (uint32_t)(us * (1UL << pwmBits) * pwmHz / 1000000.0f + 0.5f);
}

}  // namespace armmath
