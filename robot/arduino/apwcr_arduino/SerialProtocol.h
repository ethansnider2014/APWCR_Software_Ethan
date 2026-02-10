/*
  SerialProtocol.h

  Purpose:
  Line-based CSV protocol: parse commands (V, A, B, STOP, PING) into CommandState;
  send telemetry and PONG. Does not drive motors — only updates command data.
*/

#ifndef SERIALPROTOCOL_H
#define SERIALPROTOCOL_H

#include <Arduino.h>
#include "Messages.h"

class SerialProtocol {
public:
  SerialProtocol() : stream_(nullptr), bufLen_(0) {
    cmd_.vl = 0; cmd_.vr = 0; cmd_.armTarget = 0; cmd_.bucketTarget = 0;
    cmd_.stopRequested = false; cmd_.pingRequested = false; cmd_.anyMotionCmd = false;
  }

  void begin(Stream& stream) { stream_ = &stream; bufLen_ = 0; }

  // Call every loop iteration. Reads available bytes, parses complete lines, updates cmd_.
  void poll();

  const CommandState& getCommand() const { return cmd_; }
  CommandState& getCommand() { return cmd_; }

  void sendPong();
  void sendTelemetry(const TelemetryState& telem);

private:
  void parseLine(const char* line);
  Stream* stream_;
  char buf_[128];
  uint8_t bufLen_;
  CommandState cmd_;
};

#endif
