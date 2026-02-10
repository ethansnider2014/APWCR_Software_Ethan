/*
  PID.cpp

  Purpose:
  PID update with integral anti-windup (clamp integral when output saturates).
*/

#include "PID.h"
#include <Arduino.h>

void PID::setGains(float kp, float ki, float kd) {
  kp_ = kp; ki_ = ki; kd_ = kd;
}

void PID::setOutputLimits(int16_t outMin, int16_t outMax) {
  outMin_ = outMin; outMax_ = outMax;
}

int16_t PID::update(float measurement, float dt) {
  if (dt <= 0) return 0;
  float err = setpoint_ - measurement;
  integral_ += err * dt;
  float deriv = (err - lastErr_) / dt;
  lastErr_ = err;
  float out = kp_ * err + ki_ * integral_ + kd_ * deriv;
  if (out > (float)outMax_) {
    integral_ -= err * dt;  // anti-windup
    out = (float)outMax_;
  } else if (out < (float)outMin_) {
    integral_ -= err * dt;
    out = (float)outMin_;
  }
  return (int16_t)out;
}

void PID::reset() {
  integral_ = 0;
  lastErr_ = 0;
}
