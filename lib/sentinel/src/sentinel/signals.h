// Signals the monitor tracks, and one time-stamped sample of all of them.
#pragma once
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace sentinel {

enum class Sig : uint8_t {
    Rpm,          // engine speed, rpm
    Load,         // calculated engine load, %
    Coolant,      // coolant temperature, C
    Iat,          // intake air temperature, C
    Map,          // intake manifold absolute pressure, kPa
    Timing,       // ignition timing advance, degrees before TDC
    Stft,         // short-term fuel trim, %
    Ltft,         // long-term fuel trim, %
    Speed,        // vehicle speed, km/h
    Throttle,     // throttle position, %
    Maf,          // mass air flow, g/s
    Ambient,      // ambient air temperature, C
    Voltage,      // control module voltage, V
    KnockRetard,  // largest per-cylinder knock retard, degrees (>= 0)
    Pedal,        // accelerator pedal position, % (raw; rarely spans 0-100)
    Count
};

constexpr size_t kSigCount = static_cast<size_t>(Sig::Count);

struct SigInfo {
    const char* key;   // short machine name, used in JSON
    const char* label; // human name
    const char* unit;
};

const SigInfo& info(Sig s);

struct Sample {
    uint32_t t_ms = 0;
    float v[kSigCount] = {};
    uint32_t valid = 0; // bit i set when v[i] holds a fresh reading

    bool has(Sig s) const { return valid & (1u << static_cast<unsigned>(s)); }
    float get(Sig s) const { return v[static_cast<size_t>(s)]; }
    float get(Sig s, float fallback) const { return has(s) ? get(s) : fallback; }
    void set(Sig s, float x) {
        v[static_cast<size_t>(s)] = x;
        valid |= (1u << static_cast<unsigned>(s));
    }
};

} // namespace sentinel
