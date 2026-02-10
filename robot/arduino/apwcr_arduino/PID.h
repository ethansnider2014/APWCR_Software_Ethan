/*
  PID.h

  Purpose:
  Reusable PID with setpoint, update(measurement, dt), output clamping, and reset.
*/

#ifndef PID_H
#define PID_H

class PID {
public:
  PID() : kp_(0), ki_(0), kd_(0), outMin_(-255), outMax_(255),
          setpoint_(0), integral_(0), lastErr_(0), lastTime_(0) {}

  void setGains(float kp, float ki, float kd);
  void setOutputLimits(int16_t outMin, int16_t outMax);
  void setSetpoint(float sp) { setpoint_ = sp; }
  float getSetpoint() const { return setpoint_; }

  // dt in seconds. Returns clamped output.
  int16_t update(float measurement, float dt);

  void reset();

private:
  float kp_, ki_, kd_;
  int16_t outMin_, outMax_;
  float setpoint_;
  float integral_;
  float lastErr_;
  uint32_t lastTime_;
};

#endif
