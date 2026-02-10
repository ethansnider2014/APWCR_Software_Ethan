/*
APWCR Arduino Controller (Low Level Hardware Layer)

Purpose:
This Arduino sketch is the low level controller for the Autonomous Pet Waste Collection Robot (APWCR).
It acts as the real-time hardware interface for the robot while a separate Python program on the host
computer handles computer vision, state logic, and high-level control decisions.

Responsibilities on Arduino:
- Receive high-level commands from Python over USB serial (drive commands and mechanism setpoints).
- Read sensors reliably (encoders, ultrasonic, and any other low-level inputs).
- Run fast, deterministic low-level control loops (PID for wheel speed and mechanism position as needed).
- Drive actuators safely (DC motors and servos) with watchdog and safety limits.
- Send telemetry back to Python (encoder counts/speeds, ultrasonic distance, status flags).

Design note:
Serial parsing should only update the latest command state. Motors and servos are updated in timed tasks
so partial serial reads never directly move hardware.
*/

#include "Pins.h"
#include "Params.h"
#include "Messages.h"
#include "DCMotor.h"
#include "EncoderQuad.h"
#include "PID.h"
#include "DriveController.h"
#include "MechanismController.h"
#include "Ultrasonic.h"
#include "Watchdog.h"
#include "SerialProtocol.h"

// ============== Hardware objects (one per motor / encoder / PID) ==============
DCMotor motorDriveLeft, motorDriveRight, motorArm, motorBucket;
EncoderQuad encDriveLeft, encDriveRight, encArm, encBucket;
PID pidDriveLeft, pidDriveRight, pidArm, pidBucket;
DriveController drive(motorDriveLeft, motorDriveRight, encDriveLeft, encDriveRight, pidDriveLeft, pidDriveRight);
MechanismController mechanism(motorArm, motorBucket, encArm, encBucket, pidArm, pidBucket);
Ultrasonic ultrasonic;
Watchdog watchdog;
SerialProtocol protocol;

// ============== Timing (non-blocking scheduling) ==============
uint32_t lastControlMs = 0;
uint32_t lastTelemetryMs = 0;

// ============== USER TUNING SECTION ==============
// Edit these in Params.h for persistence, or override here for quick tests.
// Wheel velocity PID (setpoints in ticks/sec; output is motor duty -255..255)
#ifndef DRIVE_PID_KP
#define DRIVE_PID_KP  0.8f
#define DRIVE_PID_KI  0.2f
#define DRIVE_PID_KD  0.02f
#endif
// Arm position PID (setpoint = encoder count; output = motor duty)
#ifndef ARM_PID_KP
#define ARM_PID_KP    0.5f
#define ARM_PID_KI    0.05f
#define ARM_PID_KD    0.01f
#endif
// Bucket position PID
#ifndef BUCKET_PID_KP
#define BUCKET_PID_KP 0.5f
#define BUCKET_PID_KI 0.05f
#define BUCKET_PID_KD 0.01f
#endif
// Encoder: 48 CPR motor-side, 4x quadrature = 192 counts per motor revolution (see Params.h)
// Watchdog: no motion command for this many ms -> stop drivetrain, hold mechanisms (see Params.h WATCHDOG_TIMEOUT_MS)
// Telemetry rate: send every TELEMETRY_LOOP_MS (default 100 ms = 10 Hz)
// Control rate: run PID every CONTROL_LOOP_MS (default 10 ms = 100 Hz)

void setup() {
  Serial.begin(115200);

  // ---- Motor drivers (DRV8871 IN1/IN2) ----
  motorDriveLeft.begin(PIN_DRIVE_LEFT_IN1, PIN_DRIVE_LEFT_IN2);
  motorDriveRight.begin(PIN_DRIVE_RIGHT_IN1, PIN_DRIVE_RIGHT_IN2);
  motorArm.begin(PIN_ARM_IN1, PIN_ARM_IN2);
  motorBucket.begin(PIN_BUCKET_IN1, PIN_BUCKET_IN2);

  // ---- Encoders (quadrature A/B) ----
  encDriveLeft.begin(PIN_ENC_DRIVE_LEFT_A, PIN_ENC_DRIVE_LEFT_B);
  encDriveRight.begin(PIN_ENC_DRIVE_RIGHT_A, PIN_ENC_DRIVE_RIGHT_B);
  encArm.begin(PIN_ENC_ARM_A, PIN_ENC_ARM_B);
  encBucket.begin(PIN_ENC_BUCKET_A, PIN_ENC_BUCKET_B);

  // ---- Drivetrain velocity PIDs ----
  pidDriveLeft.setGains(DRIVE_PID_KP, DRIVE_PID_KI, DRIVE_PID_KD);
  pidDriveLeft.setOutputLimits(DRIVE_PID_OUT_MIN, DRIVE_PID_OUT_MAX);
  pidDriveRight.setGains(DRIVE_PID_KP, DRIVE_PID_KI, DRIVE_PID_KD);
  pidDriveRight.setOutputLimits(DRIVE_PID_OUT_MIN, DRIVE_PID_OUT_MAX);

  // ---- Mechanism position PIDs ----
  pidArm.setGains(ARM_PID_KP, ARM_PID_KI, ARM_PID_KD);
  pidArm.setOutputLimits(ARM_PID_OUT_MIN, ARM_PID_OUT_MAX);
  pidBucket.setGains(BUCKET_PID_KP, BUCKET_PID_KI, BUCKET_PID_KD);
  pidBucket.setOutputLimits(BUCKET_PID_OUT_MIN, BUCKET_PID_OUT_MAX);

  ultrasonic.begin(PIN_ULTRASONIC_TRIG, PIN_ULTRASONIC_ECHO);
  watchdog.begin(WATCHDOG_TIMEOUT_MS);
  protocol.begin(Serial);

  lastControlMs = millis();
  lastTelemetryMs = millis();
}

void loop() {
  uint32_t now = millis();

  // ----- Serial: parse incoming lines; only updates command state, never moves motors -----
  protocol.poll();

  CommandState& cmd = protocol.getCommand();

  // ----- One-shot: STOP -> stop all motors -----
  if (cmd.stopRequested) {
    drive.stop();
    mechanism.stop();
    cmd.stopRequested = false;
  }

  // ----- One-shot: PING -> respond PONG -----
  if (cmd.pingRequested) {
    protocol.sendPong();
    cmd.pingRequested = false;
  }

  // ----- Watchdog: feed when we received a motion command (V, A, or B) this poll -----
  if (cmd.anyMotionCmd) {
    watchdog.feed();
  }

  // ----- Safety: if no motion command for WATCHDOG_TIMEOUT_MS, stop drive and hold mechanisms -----
  if (watchdog.expired()) {
    drive.stop();
    mechanism.stop();  // target = current position, motors off
  } else {
    // ----- Timed control at 100 Hz (every CONTROL_LOOP_MS) -----
    if ((now - lastControlMs) >= CONTROL_LOOP_MS) {
      float dt = (now - lastControlMs) / 1000.0f;
      if (dt > 0.1f) dt = 0.01f;  // cap for first run or glitches
      lastControlMs = now;

      // Apply latest setpoints from host (step setpoints directly; no motion profiling yet)
      drive.setVelocity(cmd.vl, cmd.vr);
      mechanism.setArmTarget(cmd.armTarget);
      mechanism.setBucketTarget(cmd.bucketTarget);

      drive.update(dt);
      mechanism.update(dt);
      ultrasonic.update();
    }
  }

  // ----- Telemetry at 10 Hz (every TELEMETRY_LOOP_MS) — always send so host sees status/flags -----
  if ((now - lastTelemetryMs) >= TELEMETRY_LOOP_MS) {
    lastTelemetryMs = now;

    // Update encoders once for telemetry if we skipped control (e.g. watchdog expired)
    encDriveLeft.update(now);
    encDriveRight.update(now);
    encArm.update(now);
    encBucket.update(now);
    ultrasonic.update();

    TelemetryState telem;
    telem.wl = encDriveLeft.getCount();
    telem.wr = encDriveRight.getCount();
    telem.vl = encDriveLeft.getTicksPerSec();
    telem.vr = encDriveRight.getTicksPerSec();
    telem.armCount = encArm.getCount();
    telem.bucketCount = encBucket.getCount();
    telem.usMm = ultrasonic.getDistanceMm();
    telem.usValid = ultrasonic.isValid();
    telem.flags = 0;
    if (watchdog.expired()) telem.flags |= 0x01;  // bit 0 = watchdog tripped

    protocol.sendTelemetry(telem);
  }
}

/*
  Quick Test Plan (Serial Monitor at 115200, newline)

  1) PING
     Send: PING
     Expect: PONG
     Confirms serial and parser work.

  2) Drivetrain forward
     Send: V,100,100
     Expect: Both wheels spin forward; telemetry lines show vl, vr and wl, wr changing.
     Stop with: STOP

  3) Stop
     Send: STOP
     Expect: All motors stop immediately.

  4) Arm
     Send: A,500
     Expect: Arm motor moves toward encoder count 500; telemetry arm=... approaches 500.

  5) Bucket
     Send: B,-200
     Expect: Bucket motor moves toward count -200.

  6) Watchdog
     Send: V,50,50 then stop sending. After 300 ms no command, motors should stop (watchdog).
     Telemetry flags will show 0x1 when watchdog has tripped.

  7) Telemetry
     Observe lines like: S,ok,wl=...,wr=...,vl=...,vr=...,arm=...,bucket=...,us=...,flags=...
     at about 10 Hz whenever the loop is running.
*/
