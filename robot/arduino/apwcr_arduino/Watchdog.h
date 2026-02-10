/*
  Watchdog.h

  Purpose:
  Watchdog: if no valid motion command is received within timeout, expired() returns true.
  Controllers use this to stop motors when communication is lost.
*/

#ifndef WATCHDOG_H
#define WATCHDOG_H

#include <Arduino.h>

class Watchdog {
public:
  Watchdog() : timeoutMs_(300), lastFeedMs_(0) {}

  void begin(uint32_t timeoutMs) { timeoutMs_ = timeoutMs; lastFeedMs_ = millis(); }
  void feed() { lastFeedMs_ = millis(); }
  bool expired() const { return (millis() - lastFeedMs_) > timeoutMs_; }

private:
  uint32_t timeoutMs_;
  uint32_t lastFeedMs_;
};

#endif
