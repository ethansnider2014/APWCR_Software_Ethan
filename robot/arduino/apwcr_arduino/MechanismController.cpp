/*
  MechanismController.cpp

  Purpose:
  Position PID: setpoint = target counts, measurement = encoder count, output = motor duty.
*/

#include "MechanismController.h"

void MechanismController::setArmTarget(int32_t counts) {
  armTarget_ = counts;
  pidArm_.setSetpoint((float)armTarget_);
}

void MechanismController::setBucketTarget(int32_t counts) {
  bucketTarget_ = counts;
  pidBucket_.setSetpoint((float)bucketTarget_);
}

void MechanismController::update(float dt) {
  encArm_.update(millis());
  encBucket_.update(millis());
  int32_t armMeas = encArm_.getCount();
  int32_t bucketMeas = encBucket_.getCount();
  int16_t outArm = pidArm_.update((float)armMeas, dt);
  int16_t outBucket = pidBucket_.update((float)bucketMeas, dt);
  motorArm_.setDuty(outArm);
  motorBucket_.setDuty(outBucket);
}

void MechanismController::stop() {
  armTarget_ = encArm_.getCount();
  bucketTarget_ = encBucket_.getCount();
  pidArm_.setSetpoint((float)armTarget_);
  pidBucket_.setSetpoint((float)bucketTarget_);
  motorArm_.setDuty(0);
  motorBucket_.setDuty(0);
}
