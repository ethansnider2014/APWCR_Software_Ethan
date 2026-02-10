/*
  Pins.h

  Purpose:
  Central location for all Arduino pin assignments for the APWCR robot. This file prevents pin numbers
  from being scattered throughout the code and makes rewiring or board changes easy.

  What belongs here:
  - Motor driver pins (IN1/IN2 for each DC motor — DRV8871)
  - Encoder pins (channel A and channel B for each encoder)
  - Ultrasonic pins (TRIG and ECHO)
  - Servo signal pins (if applicable)

  This file contains ONLY pin definitions. No logic.
*/

#ifndef PINS_H
#define PINS_H

// ---- DRV8871 motor driver pins (IN1 / IN2 per motor) ----
// Rear left wheel
#define PIN_DRIVE_LEFT_IN1   5   // PWM capable on Mega
#define PIN_DRIVE_LEFT_IN2   6   // PWM capable on Mega
// Rear right wheel
#define PIN_DRIVE_RIGHT_IN1  7
#define PIN_DRIVE_RIGHT_IN2  8
// Front mechanism: arm motor
#define PIN_ARM_IN1          9
#define PIN_ARM_IN2          10
// Front mechanism: bucket motor
#define PIN_BUCKET_IN1       11
#define PIN_BUCKET_IN2       12

// ---- Quadrature encoder pins (A and B channels) ----
// Rear left wheel encoder
#define PIN_ENC_DRIVE_LEFT_A  2   // interrupt-capable preferred (Mega: 2,3,18,19,20,21)
#define PIN_ENC_DRIVE_LEFT_B  3
// Rear right wheel encoder
#define PIN_ENC_DRIVE_RIGHT_A 18
#define PIN_ENC_DRIVE_RIGHT_B 19
// Arm encoder
#define PIN_ENC_ARM_A         20
#define PIN_ENC_ARM_B         21
// Bucket encoder (TODO: confirm pin assignment on physical board)
#define PIN_ENC_BUCKET_A      50  // TODO placeholder — set to actual A channel pin
#define PIN_ENC_BUCKET_B      51  // TODO placeholder — set to actual B channel pin

// ---- Ultrasonic (HC-SR04) ----
#define PIN_ULTRASONIC_TRIG   22
#define PIN_ULTRASONIC_ECHO   23

// ---- Servo (lid; if used) ----
// #define PIN_LID_SERVO      44  // TODO uncomment and set when lid servo is wired

#endif