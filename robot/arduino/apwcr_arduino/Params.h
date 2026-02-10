/*
  Params.h

  Purpose:
  Central location for robot constants and tunable parameters. Teammates can safely edit values here
  without touching control logic or hardware driver code.

  Typical contents:
  - Robot geometry (track width, wheel radius)
  - Encoder parameters (CPR, quadrature factor, gear ratio)
  - Derived values and limits (max speeds, max PWM, timeouts)
  - Control parameters (PID gains, ramp rates, tolerances)
  - Task rates (drive update Hz, telemetry Hz, ultrasonic Hz)
*/

#ifndef PARAMS_H
#define PARAMS_H

// ---- Timing (used by main loop) ----
#define CONTROL_LOOP_MS       10   // 100 Hz control update
#define TELEMETRY_LOOP_MS     100  // 10 Hz telemetry
#define WATCHDOG_TIMEOUT_MS   300  // Stop motors if no command received for this long

// ---- Encoder ----
// 48 CPR at motor shaft; quadrature 4x = 192 counts per motor revolution
#define ENCODER_CPR_MOTOR     48
#define ENCODER_QUAD_FACTOR   4
#define ENCODER_COUNTS_PER_REV (ENCODER_CPR_MOTOR * ENCODER_QUAD_FACTOR)  // 192

// ---- Drivetrain velocity PID (wheel speed in ticks/sec) ----
#define DRIVE_PID_KP         0.8f
#define DRIVE_PID_KI         0.2f
#define DRIVE_PID_KD         0.02f
#define DRIVE_PID_OUT_MIN    -255
#define DRIVE_PID_OUT_MAX    255

// ---- Mechanism position PID (encoder counts) ----
#define ARM_PID_KP           0.5f
#define ARM_PID_KI           0.05f
#define ARM_PID_KD           0.01f
#define ARM_PID_OUT_MIN      -255
#define ARM_PID_OUT_MAX      255

#define BUCKET_PID_KP        0.5f
#define BUCKET_PID_KI        0.05f
#define BUCKET_PID_KD        0.01f
#define BUCKET_PID_OUT_MIN   -255
#define BUCKET_PID_OUT_MAX   255

// ---- Motor / safety ----
#define MOTOR_DUTY_MAX        255

#endif
