#pragma once

#include <Arduino.h>

// The Pololu carrier provides the pull-ups. Release both lines to signal HIGH.
class SoftTofWire {
public:
  SoftTofWire(uint8_t sda, uint8_t scl) : sda_(sda), scl_(scl) {}

  void begin() {
    pinMode(sda_, INPUT);
    pinMode(scl_, INPUT);
  }

  void clearError() { hadError_ = false; }
  bool hadError() const { return hadError_; }

  void beginTransmission(uint8_t address) {
    status_ = 0;
    if (!start()) {
      status_ = 4;
    } else if (!sendByte(address << 1)) {
      status_ = 2;
    }
  }

  size_t write(uint8_t value) {
    if (status_ != 0) return 0;
    if (sendByte(value)) return 1;
    status_ = 3;
    return 0;
  }

  uint8_t endTransmission() {
    if (active_ && !stop()) status_ = 4;
    if (status_ != 0) hadError_ = true;
    return status_;
  }

  uint8_t requestFrom(uint8_t address, uint8_t count) {
    received_ = 0;
    readIndex_ = 0;
    bool ok = count <= sizeof(buffer_) && start() && sendByte((address << 1) | 1);
    while (ok && received_ < count) {
      const bool more = received_ + 1 < count;
      ok = receiveByte(buffer_[received_], more);
      if (ok) ++received_;
    }
    if (active_ && !stop()) ok = false;
    if (!ok) {
      hadError_ = true;
      received_ = 0;
    }
    return received_;
  }

  int read() { return readIndex_ < received_ ? buffer_[readIndex_++] : 0; }

private:
  const uint8_t sda_;
  const uint8_t scl_;
  uint8_t buffer_[17] = {};
  uint8_t received_ = 0;
  uint8_t readIndex_ = 0;
  uint8_t status_ = 0;
  bool active_ = false;
  bool hadError_ = false;

  static void low(uint8_t pin) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }

  static void halfPeriod() { delayMicroseconds(5); }

  bool raiseClock() {
    pinMode(scl_, INPUT);
    const uint32_t started = micros();
    while (digitalRead(scl_) == LOW) {
      if (micros() - started >= 2000) return false;
    }
    halfPeriod();
    return true;
  }

  bool start() {
    pinMode(sda_, INPUT);
    if (!raiseClock() || digitalRead(sda_) == LOW) return false;
    low(sda_);
    halfPeriod();
    low(scl_);
    active_ = true;
    return true;
  }

  bool stop() {
    low(scl_);
    low(sda_);
    halfPeriod();
    const bool clockReleased = raiseClock();
    pinMode(sda_, INPUT);
    halfPeriod();
    active_ = false;
    return clockReleased && digitalRead(sda_) == HIGH;
  }

  bool sendBit(bool bit) {
    if (bit) pinMode(sda_, INPUT);
    else low(sda_);
    halfPeriod();
    const bool ok = raiseClock();
    low(scl_);
    return ok;
  }

  bool receiveBit(bool& bit) {
    pinMode(sda_, INPUT);
    halfPeriod();
    const bool ok = raiseClock();
    bit = digitalRead(sda_) == HIGH;
    low(scl_);
    return ok;
  }

  bool sendByte(uint8_t value) {
    for (uint8_t mask = 0x80; mask != 0; mask >>= 1) {
      if (!sendBit((value & mask) != 0)) return false;
    }
    bool nack = true;
    return receiveBit(nack) && !nack;
  }

  bool receiveByte(uint8_t& value, bool more) {
    value = 0;
    for (uint8_t i = 0; i < 8; ++i) {
      bool bit;
      if (!receiveBit(bit)) return false;
      value = (value << 1) | bit;
    }
    return sendBit(!more);
  }
};
