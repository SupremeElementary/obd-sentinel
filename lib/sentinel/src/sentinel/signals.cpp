#include "sentinel/signals.h"

namespace sentinel {

static const SigInfo kInfo[kSigCount] = {
    {"rpm", "Engine speed", "rpm"},
    {"load", "Engine load", "%"},
    {"coolant", "Coolant temp", "C"},
    {"iat", "Intake air temp", "C"},
    {"map", "Manifold pressure", "kPa"},
    {"timing", "Ignition timing", "deg"},
    {"stft", "Short-term fuel trim", "%"},
    {"ltft", "Long-term fuel trim", "%"},
    {"speed", "Speed", "km/h"},
    {"throttle", "Throttle", "%"},
    {"maf", "Mass air flow", "g/s"},
    {"ambient", "Ambient temp", "C"},
    {"voltage", "System voltage", "V"},
    {"knock_retard", "Knock retard", "deg"},
    {"pedal", "Accelerator pedal", "%"},
};

const SigInfo& info(Sig s) { return kInfo[static_cast<size_t>(s)]; }

} // namespace sentinel
