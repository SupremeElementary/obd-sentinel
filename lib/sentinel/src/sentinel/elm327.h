// Driver for ELM327-compatible OBD2 adapters, and the polling loop on top.
//
// The driver talks to the adapter through a Transport, so the same code
// runs over Bluetooth on the ESP32 and against the simulated car on a PC.
#pragma once
#include <string>
#include <vector>

#include "sentinel/pids.h"

namespace sentinel {

// A byte pipe to the adapter. read() must not block.
struct Transport {
    virtual ~Transport() = default;
    virtual bool write(const char* data, size_t n) = 0;
    virtual int read(char* buf, size_t n) = 0; // bytes read, 0 if none waiting
};

struct Clock {
    virtual ~Clock() = default;
    virtual uint32_t millis() = 0;
    virtual void sleep_ms(uint32_t ms) = 0;
};

enum class ElmResult { Ok, NoData, Negative, Timeout, Error };

class Elm327 {
  public:
    Elm327(Transport& t, Clock& c) : io_(t), clock_(c) {}

    // Reset the adapter and point it at the engine computer.
    bool init(const VehicleProfile& profile);

    // Send one line, collect everything up to the '>' prompt.
    ElmResult command(const std::string& cmd, std::string& reply, uint32_t timeout_ms = 1500);

    // Request one value and decode it.
    ElmResult query(const PidDef& pid, float& value);

    const std::string& adapter_version() const { return version_; }

    // Pull the data bytes for (service, id) out of a raw adapter reply.
    static ElmResult parse_reply(const std::string& reply, uint8_t service, uint16_t id,
                                 std::vector<uint8_t>& data);
    static std::string request_text(const PidDef& pid);

  private:
    Transport& io_;
    Clock& clock_;
    std::string version_;
};

// Polls every supported PID on its schedule and assembles Samples.
class Poller {
  public:
    Poller(Elm327& elm, const VehicleProfile& profile);

    // Ask for every PID once and remember which ones the car answers.
    // Returns the number supported.
    size_t probe();

    // Run one polling cycle. Returns false when the engine computer has
    // stopped answering (ignition off or link lost).
    bool cycle(Sample& out);

    bool supported(size_t pid_index) const { return state_[pid_index].supported; }
    bool has_direct_knock() const;
    const VehicleProfile& profile() const { return profile_; }

  private:
    struct PidState {
        bool supported = false;
        uint8_t failures = 0;
    };
    Elm327& elm_;
    const VehicleProfile& profile_;
    std::vector<PidState> state_;
    Sample held_;
    uint32_t held_cycle_[kSigCount] = {};
    uint32_t cycle_no_ = 0;
};

} // namespace sentinel
