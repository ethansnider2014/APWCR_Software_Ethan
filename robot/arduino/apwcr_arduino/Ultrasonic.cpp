/*
  Ultrasonic.cpp

  Purpose:
  Non-blocking HC-SR04: trigger, wait for echo with timeout, compute distance in mm.
*/

#include "Ultrasonic.h"

#define TRIG_DURATION_US  10
#define ECHO_TIMEOUT_US   (30 * 1000)  // 30 ms max for ~5 m
#define US_PER_MM         5.8f         // ~340 m/s -> ~5.8 us/mm one-way

void Ultrasonic::begin(uint8_t trigPin, uint8_t echoPin) {
  trigPin_ = trigPin;
  echoPin_ = echoPin;
  pinMode(trigPin_, OUTPUT);
  pinMode(echoPin_, INPUT);
  digitalWrite(trigPin_, LOW);
  state_ = 0;
  distanceMm_ = 0;
  valid_ = false;
}

void Ultrasonic::update() {
  uint32_t now = micros();
  switch (state_) {
    case 0:
      digitalWrite(trigPin_, HIGH);
      startUs_ = now;
      state_ = 1;
      break;
    case 1:
      if ((now - startUs_) >= TRIG_DURATION_US) {
        digitalWrite(trigPin_, LOW);
        waitStartUs_ = now;
        state_ = 2;
      }
      break;
    case 2:
      if (digitalRead(echoPin_) == HIGH) {
        startUs_ = now;
        state_ = 3;
      } else if ((now - waitStartUs_) > 50000) {
        state_ = 0;
      }
      break;
    case 3:
      if (digitalRead(echoPin_) == LOW) {
        uint32_t dur = now - startUs_;
        if (dur < ECHO_TIMEOUT_US) {
          distanceMm_ = (uint16_t)((float)dur / US_PER_MM);
          valid_ = true;
        } else {
          valid_ = false;
        }
        state_ = 0;
      } else if ((now - startUs_) > ECHO_TIMEOUT_US) {
        valid_ = false;
        state_ = 0;
      }
      break;
    default:
      state_ = 0;
      break;
  }
}
