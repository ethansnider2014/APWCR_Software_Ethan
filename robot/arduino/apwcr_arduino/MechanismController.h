/*
  MechanismController.h

  Purpose:
  Arm and bucket position control: target encoder counts -> position PID -> DCMotor.
  Two motors, two encoders, two PIDs (position loop).
*/

#ifndef MECHANISMCONTROLLER_H
#define MECHANISMCONTROLLER_H

#include "DCMotor.h"
#include "EncoderQuad.h"
#include "PID.h"

class MechanismController {
public:
  MechanismController(DCMotor& motorArm, DCMotor& motorBucket,
                      EncoderQuad& encArm, EncoderQuad& encBucket,
                      PID& pidArm, PID& pidBucket)
    : motorArm_(motorArm), motorBucket_(motorBucket),
      encArm_(encArm), encBucket_(encBucket),
      pidArm_(pidArm), pidBucket_(pidBucket),
      armTarget_(0), bucketTarget_(0) {}

  void setArmTarget(int32_t counts);
  void setBucketTarget(int32_t counts);
  void update(float dt);  // Run position PID and command motors
  void stop();

private:
  DCMotor& motorArm_, & motorBucket_;
  EncoderQuad& encArm_, & encBucket_;
  PID& pidArm_, & pidBucket_;
  int32_t armTarget_, bucketTarget_;
};

#endif
