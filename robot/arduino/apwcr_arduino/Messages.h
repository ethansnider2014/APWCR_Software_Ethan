/*
  Messages.h

  Purpose:
  Defines the command and telemetry data structures used across the Arduino codebase. This provides a
  single source of truth for what the Arduino expects from Python and what Arduino reports back.

  Protocol (line-based CSV, newline terminated):
  Commands from host:
    V,<vl>,<vr>     — drivetrain velocity setpoints (ticks/sec, left and right)
    A,<target>      — arm position target (encoder counts)
    B,<target>      — bucket position target (encoder counts)
    STOP            — immediate stop all motors
    PING            — Arduino responds with PONG

  Telemetry from Arduino (~10 Hz):
    S,ok,wl=<count>,wr=<count>,vl=<vel>,vr=<vel>,arm=<count>,bucket=<count>,us=<mm>,flags=<hex>
*/

#ifndef MESSAGES_H
#define MESSAGES_H

#include <Arduino.h>

// Command state (updated by SerialProtocol when a line is parsed; read by control tasks)
struct CommandState {
  int32_t vl;           // left wheel velocity setpoint (ticks/sec)
  int32_t vr;           // right wheel velocity setpoint (ticks/sec)
  int32_t armTarget;    // arm position target (encoder counts)
  int32_t bucketTarget; // bucket position target (encoder counts)
  bool stopRequested;   // true when STOP received
  bool pingRequested;   // true when PING received
  bool anyMotionCmd;    // true when V, A, or B received (for watchdog feed)
};

// Telemetry (filled by main loop, sent by SerialProtocol)
struct TelemetryState {
  int32_t wl, wr;       // left/right wheel encoder counts
  int32_t vl, vr;       // left/right wheel speed (ticks/sec)
  int32_t armCount;     // arm encoder count
  int32_t bucketCount;  // bucket encoder count
  uint16_t usMm;        // ultrasonic distance in mm (0 if invalid)
  bool usValid;         // ultrasonic reading valid
  uint8_t flags;        // status flags (bitfield)
};

#endif
