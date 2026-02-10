/*
  DriveController.h

  Purpose:
  Differential drive: velocity setpoints (ticks/sec) -> velocity PID -> DCMotor.
  Uses two EncoderQuad (for speed) and two PID (velocity loop).
*/

#ifndef DRIVECONTROLLER_H
#define DRIVECONTROLLER_H

#include "DCMotor.h"
#include "EncoderQuad.h"
#include "PID.h"

class DriveController {
public:
  DriveController(DCMotor& motorLeft, DCMotor& motorRight,
                  EncoderQuad& encLeft, EncoderQuad& encRight,
                  PID& pidLeft, PID& pidRight)
    : motorL_(motorLeft), motorR_(motorRight),
      encL_(encLeft), encR_(encRight),
      pidL_(pidLeft), pidR_(pidRight),
      vlSet_(0), vrSet_(0) {}

  void setVelocity(int32_t vlTicksPerSec, int32_t vrTicksPerSec);
  void update(float dt);  // Run velocity PID and command motors
  void stop();

private:
  DCMotor& motorL_, & motorR_;
  EncoderQuad& encL_, & encR_;
  PID& pidL_, & pidR_;
  int32_t vlSet_, vrSet_;
};

#endif
