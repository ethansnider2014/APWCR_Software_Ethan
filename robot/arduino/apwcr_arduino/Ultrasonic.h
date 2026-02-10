/*
  Ultrasonic.h

  Purpose:
  Non-blocking HC-SR04 interface. update() runs a state machine; getDistanceMm() and isValid() report result.
*/

#ifndef ULTRASONIC_H
#define ULTRASONIC_H

#include <Arduino.h>

class Ultrasonic {
public:
  Ultrasonic() : trigPin_(0), echoPin_(0), state_(0), startUs_(0), waitStartUs_(0), distanceMm_(0), valid_(false) {}

  void begin(uint8_t trigPin, uint8_t echoPin);
  void update();  // Call frequently; non-blocking state machine

  uint16_t getDistanceMm() const { return distanceMm_; }
  bool isValid() const { return valid_; }

private:
  uint8_t trigPin_, echoPin_;
  uint8_t state_;
  uint32_t startUs_;
  uint32_t waitStartUs_;  // for timeout while waiting for echo
  uint16_t distanceMm_;
  bool valid_;
};

#endif
