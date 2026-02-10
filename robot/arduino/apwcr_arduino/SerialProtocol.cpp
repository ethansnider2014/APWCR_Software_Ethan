/*
  SerialProtocol.cpp

  Purpose:
  Parse: V,<vl>,<vr> | A,<target> | B,<target> | STOP | PING.
  Send: S,ok,wl=...,wr=...,vl=...,vr=...,arm=...,bucket=...,us=...,flags=... and PONG.
*/

#include "SerialProtocol.h"
#include <stdlib.h>

void SerialProtocol::poll() {
  if (!stream_) return;
  cmd_.anyMotionCmd = false;  // Set true only when we parse V, A, or B this round
  while (stream_->available() && bufLen_ < (sizeof(buf_) - 1)) {
    char c = (char)stream_->read();
    if (c == '\n' || c == '\r') {
      if (bufLen_ > 0) {
        buf_[bufLen_] = '\0';
        parseLine(buf_);
        bufLen_ = 0;
      }
    } else {
      buf_[bufLen_++] = c;
    }
  }
  if (bufLen_ >= (sizeof(buf_) - 1)) bufLen_ = 0;
}

void SerialProtocol::parseLine(const char* line) {
  if (line[0] == 'V' && line[1] == ',') {
    long vl = atol(line + 2);
    const char* p = strchr(line + 2, ',');
    long vr = p ? atol(p + 1) : 0;
    cmd_.vl = (int32_t)vl;
    cmd_.vr = (int32_t)vr;
    cmd_.anyMotionCmd = true;
  } else if (line[0] == 'A' && line[1] == ',') {
    cmd_.armTarget = (int32_t)atol(line + 2);
    cmd_.anyMotionCmd = true;
  } else if (line[0] == 'B' && line[1] == ',') {
    cmd_.bucketTarget = (int32_t)atol(line + 2);
    cmd_.anyMotionCmd = true;
  } else if (strcmp(line, "STOP") == 0) {
    cmd_.stopRequested = true;
  } else if (strcmp(line, "PING") == 0) {
    cmd_.pingRequested = true;
  }
}

void SerialProtocol::sendPong() {
  if (!stream_) return;
  stream_->println("PONG");
}

void SerialProtocol::sendTelemetry(const TelemetryState& telem) {
  if (!stream_) return;
  stream_->print("S,ok,wl=");
  stream_->print(telem.wl);
  stream_->print(",wr=");
  stream_->print(telem.wr);
  stream_->print(",vl=");
  stream_->print(telem.vl);
  stream_->print(",vr=");
  stream_->print(telem.vr);
  stream_->print(",arm=");
  stream_->print(telem.armCount);
  stream_->print(",bucket=");
  stream_->print(telem.bucketCount);
  stream_->print(",us=");
  stream_->print(telem.usValid ? telem.usMm : 0);
  stream_->print(",flags=");
  stream_->println(telem.flags, HEX);
}
