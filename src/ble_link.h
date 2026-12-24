// Bluetooth Low Energy link to an ELM327-style adapter.
//
// These adapters expose a "serial port over BLE": one characteristic that
// accepts writes and one that notifies with the reply. There is no standard
// for which UUIDs they use, so instead of hard-coding one vendor's layout
// this picks the characteristics by what they can do.
#pragma once
#include <Arduino.h>
#include <NimBLEDevice.h>

#include <string>
#include <vector>

#include "sentinel/elm327.h"

class BleLink : public sentinel::Transport {
  public:
    void begin();
    // Scan and connect. Blocks for a few seconds. Returns true when a
    // usable serial service was found and subscribed.
    bool connect(const std::vector<const char*>& name_hints);
    bool connected() const { return client_ && client_->isConnected() && tx_; }
    void disconnect();
    const std::string& device_name() const { return name_; }

    bool write(const char* data, size_t n) override;
    int read(char* buf, size_t n) override;

  private:
    bool find_serial_service();
    static void on_notify(NimBLERemoteCharacteristic* c, uint8_t* data, size_t len, bool notify);

    NimBLEClient* client_ = nullptr;
    NimBLERemoteCharacteristic* tx_ = nullptr; // we write here
    NimBLERemoteCharacteristic* rx_ = nullptr; // adapter notifies here
    bool tx_with_response_ = false;
    std::string name_;
};

struct ArduinoClock : sentinel::Clock {
    uint32_t millis() override { return ::millis(); }
    void sleep_ms(uint32_t ms) override { delay(ms); }
};
