#include "sentinel/pids.h"

#include <algorithm>

namespace sentinel {

#define STD_PIDS                                                                              \
    {Sig::Rpm, 0x01, 0x0C, 2, Decode::U16_Quarter, 1, true, "SAE J1979"},                     \
    {Sig::Load, 0x01, 0x04, 1, Decode::U8_Percent, 1, true, "SAE J1979"},                     \
    {Sig::Timing, 0x01, 0x0E, 1, Decode::U8_HalfMinus64, 1, true, "SAE J1979"},               \
    {Sig::Map, 0x01, 0x0B, 1, Decode::U8, 1, true, "SAE J1979"},                              \
    {Sig::Iat, 0x01, 0x0F, 1, Decode::U8_Minus40, 1, true, "SAE J1979"},                      \
    {Sig::Stft, 0x01, 0x06, 1, Decode::U8_Trim, 1, true, "SAE J1979"},                        \
    {Sig::Throttle, 0x01, 0x11, 1, Decode::U8_Percent, 1, true, "SAE J1979"},                 \
    {Sig::Pedal, 0x01, 0x49, 1, Decode::U8_Percent, 1, true, "SAE J1979"},                    \
    {Sig::Speed, 0x01, 0x0D, 1, Decode::U8, 2, true, "SAE J1979"},                            \
    {Sig::Maf, 0x01, 0x10, 2, Decode::U16_Hundredth, 2, true, "SAE J1979"},                   \
    {Sig::Ltft, 0x01, 0x07, 1, Decode::U8_Trim, 5, true, "SAE J1979"},                        \
    {Sig::Coolant, 0x01, 0x05, 1, Decode::U8_Minus40, 5, true, "SAE J1979"},                  \
    {Sig::Voltage, 0x01, 0x42, 2, Decode::U16_Thousandth, 5, true, "SAE J1979"},              \
    {Sig::Ambient, 0x01, 0x46, 1, Decode::U8_Minus40, 10, true, "SAE J1979"}

static const PidDef kGenericPids[] = {STD_PIDS};

// Knock retard per cylinder. UNVERIFIED: the identifiers and the scaling
// (signed 16-bit, hundredths of a degree) come from an open-source Simos 18
// logger that itself lists them as untested. The firmware probes them at
// start-up and drops any the car rejects. All four map to Sig::KnockRetard;
// the poller keeps the largest of the four.
static const PidDef kGtiPids[] = {
    STD_PIDS,
    {Sig::KnockRetard, 0x22, 0x200A, 2, Decode::S16_Hundredth_Abs, 1, false, "cyl 1, unverified"},
    {Sig::KnockRetard, 0x22, 0x200B, 2, Decode::S16_Hundredth_Abs, 1, false, "cyl 2, unverified"},
    {Sig::KnockRetard, 0x22, 0x200C, 2, Decode::S16_Hundredth_Abs, 1, false, "cyl 3, unverified"},
    {Sig::KnockRetard, 0x22, 0x200D, 2, Decode::S16_Hundredth_Abs, 1, false, "cyl 4, unverified"},
};

const VehicleProfile& generic_obd2() {
    static const VehicleProfile p = {
        "Generic OBD2 car", "Any 2008+ petrol car with CAN-bus OBD2.", "7E0", "7E8",
        kGenericPids, sizeof(kGenericPids) / sizeof(kGenericPids[0])};
    return p;
}

const VehicleProfile& vw_gti_mk7() {
    static const VehicleProfile p = {
        "2017 Volkswagen GTI (MK7)",
        "2.0L turbocharged direct-injection four cylinder (EA888 Gen 3), "
        "Continental Simos 18 engine computer, air-to-air intercooler, premium fuel.",
        "7E0", "7E8", kGtiPids, sizeof(kGtiPids) / sizeof(kGtiPids[0])};
    return p;
}

bool decode_value(Decode d, const uint8_t* b, size_t n, float& out) {
    auto u16 = [&]() { return static_cast<uint16_t>((b[0] << 8) | b[1]); };
    switch (d) {
    case Decode::U8:
        if (n < 1) return false;
        out = b[0];
        return true;
    case Decode::U8_Percent:
        if (n < 1) return false;
        out = b[0] * 100.0f / 255.0f;
        return true;
    case Decode::U8_Minus40:
        if (n < 1) return false;
        out = b[0] - 40.0f;
        return true;
    case Decode::U8_Trim:
        if (n < 1) return false;
        out = (b[0] - 128.0f) * 100.0f / 128.0f;
        return true;
    case Decode::U8_HalfMinus64:
        if (n < 1) return false;
        out = b[0] / 2.0f - 64.0f;
        return true;
    case Decode::U16_Quarter:
        if (n < 2) return false;
        out = u16() / 4.0f;
        return true;
    case Decode::U16_Hundredth:
        if (n < 2) return false;
        out = u16() / 100.0f;
        return true;
    case Decode::U16_Thousandth:
        if (n < 2) return false;
        out = u16() / 1000.0f;
        return true;
    case Decode::S16_Hundredth_Abs:
        if (n < 2) return false;
        out = std::fabs(static_cast<int16_t>(u16()) / 100.0f);
        return true;
    }
    return false;
}

size_t encode_value(Decode d, float v, uint8_t* out) {
    auto clampi = [](float x, float lo, float hi) {
        return static_cast<long>(std::lround(std::min(std::max(x, lo), hi)));
    };
    auto put16 = [&](long x) {
        out[0] = static_cast<uint8_t>((x >> 8) & 0xFF);
        out[1] = static_cast<uint8_t>(x & 0xFF);
        return static_cast<size_t>(2);
    };
    switch (d) {
    case Decode::U8: out[0] = clampi(v, 0, 255); return 1;
    case Decode::U8_Percent: out[0] = clampi(v * 255.0f / 100.0f, 0, 255); return 1;
    case Decode::U8_Minus40: out[0] = clampi(v + 40.0f, 0, 255); return 1;
    case Decode::U8_Trim: out[0] = clampi(v * 128.0f / 100.0f + 128.0f, 0, 255); return 1;
    case Decode::U8_HalfMinus64: out[0] = clampi((v + 64.0f) * 2.0f, 0, 255); return 1;
    case Decode::U16_Quarter: return put16(clampi(v * 4.0f, 0, 65535));
    case Decode::U16_Hundredth: return put16(clampi(v * 100.0f, 0, 65535));
    case Decode::U16_Thousandth: return put16(clampi(v * 1000.0f, 0, 65535));
    // The sign convention on the car is unconfirmed, so the decoder takes the
    // magnitude. The simulator sends a negative angle to exercise that.
    case Decode::S16_Hundredth_Abs: return put16(clampi(-std::fabs(v) * 100.0f, -32768, 32767));
    }
    return 0;
}

} // namespace sentinel
