/*
  DriveController.cpp

  Purpose:
  Velocity PID: setpoint = vl/vr (ticks/sec), measurement = encoder ticks/sec, output = motor duty.
*/

#include "DriveController.h"

void DriveController::setVelocity(int32_t vlTicksPerSec, int32_t vrTicksPerSec) {
  vlSet_ = vlTicksPerSec;
  vrSet_ = vrTicksPerSec;
  pidL_.setSetpoint((float)vlSet_);
  pidR_.setSetpoint((float)vrSet_);
}

void DriveController::update(float dt) {
  encL_.update(millis());
  encR_.update(millis());
  int32_t vlMeas = encL_.getTicksPerSec();
  int32_t vrMeas = encR_.getTicksPerSec();
  int16_t outL = pidL_.update((float)vlMeas, dt);
  int16_t outR = pidR_.update((float)vrMeas, dt);
  motorL_.setDuty(outL);
  motorR_.setDuty(outR);
}

void DriveController::stop() {
  vlSet_ = 0;
  vrSet_ = 0;
  pidL_.setSetpoint(0);
  pidR_.setSetpoint(0);
  pidL_.reset();
  pidR_.reset();
  motorL_.stop();
  motorR_.stop();
}
