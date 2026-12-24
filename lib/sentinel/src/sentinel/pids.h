// What to ask the engine computer for, and how to decode each answer.
//
// Two kinds of request:
//   service 0x01  standard OBD2 "live data", the same on every car since 2008
//   service 0x22  UDS ReadDataByIdentifier, manufacturer-specific
//
// Every entry carries a `verified` flag. Standard PIDs are defined by
// SAE J1979 and are marked verified. The VW entries come from community
// sources and have NOT been confirmed on a car by this project; see
// docs/VW_GTI.md.
#pragma once
#include "sentinel/signals.h"

namespace sentinel {

enum class Decode : uint8_t {
    U8,              // A
    U8_Percent,      // A * 100 / 255
    U8_Minus40,      // A - 40
    U8_Trim,         // (A - 128) * 100 / 128
    U8_HalfMinus64,  // A / 2 - 64
    U16_Quarter,     // (256A + B) / 4
    U16_Hundredth,   // (256A + B) / 100
    U16_Thousandth,  // (256A + B) / 1000
    S16_Hundredth_Abs // |signed(256A + B)| / 100
};

struct PidDef {
    Sig sig;
    uint8_t service;   // 0x01 or 0x22
    uint16_t id;       // PID (service 01) or DID (service 22)
    uint8_t bytes;     // data bytes expected
    Decode decode;
    uint8_t every;     // poll every Nth cycle (1 = every cycle)
    bool verified;
    const char* note;
};

struct VehicleProfile {
    const char* name;        // shown to the driver and sent to the model
    const char* description; // one line of engine context for the model
    const char* tx_header;   // CAN id requests are sent to, e.g. "7E0"
    const char* rx_filter;   // CAN id the engine computer answers on
    const PidDef* pids;
    size_t pid_count;
};

// 2017 VW GTI (MK7, 2.0 TSI EA888 Gen 3, Continental Simos 18).
const VehicleProfile& vw_gti_mk7();
// Standard PIDs only. Works on any OBD2 car; no direct knock reading.
const VehicleProfile& generic_obd2();

// Decode `n` data bytes. Returns false if there are too few bytes.
bool decode_value(Decode d, const uint8_t* data, size_t n, float& out);
// Inverse of decode_value, used by the simulator and the tests.
size_t encode_value(Decode d, float value, uint8_t* out);

} // namespace sentinel
