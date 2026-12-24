// Runs simulated drives through the real monitoring code and collects what
// it reported. Shared by the simulator program and the scenario tests.
#pragma once
#include <set>
#include <string>
#include <vector>

#include "car.h"
#include "sentinel/detector.h"

namespace sim {

struct RunResult {
    std::vector<sentinel::Alert> alerts;
    std::vector<sentinel::Sample> trace; // about one sample per second
    std::vector<sentinel::Derived> trace_ctx;
    size_t samples = 0;
    bool direct_knock = false;
    float maturity = 0;

    std::set<sentinel::RuleId> rules() const {
        std::set<sentinel::RuleId> out;
        for (const auto& a : alerts) out.insert(a.rule);
        return out;
    }
};

// One complete drive: connect to the adapter, probe the car, poll until the
// drive ends. `uds` controls whether the simulated car answers the
// manufacturer-specific knock requests.
inline RunResult run_drive(const DriveSpec& spec, sentinel::Baseline& baseline,
                           const sentinel::VehicleProfile& profile, bool uds,
                           bool keep_trace = false) {
    RunResult result;
    SimClock clock;
    FakeElm adapter(profile, clock, uds);
    Car car(spec);
    adapter.attach(&car);

    sentinel::Elm327 elm(adapter, clock);
    if (!elm.init(profile)) return result;
    sentinel::Poller poller(elm, profile);
    poller.probe();
    result.direct_knock = poller.has_direct_knock();

    sentinel::Detector detector(baseline);
    uint32_t last = clock.t;
    while (!car.finished()) {
        // Poll at roughly 2 Hz, or as fast as the adapter allows.
        if (clock.t - last < 500) clock.t = last + 500;
        car.step((clock.t - last) / 1000.0f);
        last = clock.t;

        sentinel::Sample s;
        if (!poller.cycle(s)) continue;
        s.t_ms = clock.t;
        sentinel::Alert fired[4];
        const size_t n = detector.update(s, fired, 4);
        for (size_t i = 0; i < n; i++) result.alerts.push_back(fired[i]);
        if (keep_trace && result.samples % 2 == 0) {
            result.trace.push_back(s);
            result.trace_ctx.push_back(detector.derived());
        }
        result.samples++;
    }
    result.maturity = detector.maturity();
    return result;
}

// The learning period: a couple of weeks of ordinary, healthy driving.
inline size_t learn_baseline(sentinel::Baseline& baseline, const sentinel::VehicleProfile& profile,
                             bool uds, int drives = 14) {
    size_t false_alerts = 0;
    for (int i = 0; i < drives; i++) {
        DriveSpec spec;
        spec.seed = 100 + i;
        spec.minutes = 25;
        spec.ambient_c = 12.0f + (i * 7) % 14; // 12 to 25 C
        false_alerts += run_drive(spec, baseline, profile, uds).alerts.size();
    }
    return false_alerts;
}

struct Scenario {
    const char* name;
    const char* what;
    DriveSpec spec;
    std::set<sentinel::RuleId> expect;
    // Other rules that may legitimately fire too, because the symptoms overlap.
    std::set<sentinel::RuleId> also_ok;

    bool matches(const std::set<sentinel::RuleId>& fired) const {
        for (auto r : expect)
            if (!fired.count(r)) return false;
        for (auto r : fired)
            if (!expect.count(r) && !also_ok.count(r)) return false;
        return true;
    }
};

inline std::vector<Scenario> scenarios() {
    using sentinel::RuleId;
    std::vector<Scenario> v;
    auto add = [&](const char* name, const char* what, std::set<RuleId> expect) -> DriveSpec& {
        Scenario s{name, what, DriveSpec(), std::move(expect), {}};
        s.spec.seed = 900 + static_cast<uint32_t>(v.size());
        v.push_back(s);
        return v.back().spec;
    };
    add("healthy_mild", "Healthy car, 18 C day", {}).ambient_c = 18;
    add("healthy_warm", "Healthy car, 30 C day", {}).ambient_c = 30;
    {
        DriveSpec& s = add("heat_soak_knock", "39 C day, stop-and-go traffic, then hard acceleration",
                           {RuleId::HeatKnock});
        s.ambient_c = 39;
        s.traffic = true;
        s.cold_start = false;
    }
    add("bad_fuel", "Low-octane fuel: knock under load, intake temps normal", {RuleId::Knock})
        .faults.bad_fuel = true;
    add("boost_leak", "Charge pipe leak: 30% of boost lost", {RuleId::BoostLow})
        .faults.boost_leak = true;
    add("lean_under_load", "Weak fuel pump: trims climb at high load", {RuleId::LeanUnderLoad})
        .faults.lean_under_load = true;
    // Just under the lean rule's load threshold the same fault shows up as a
    // fuel trim far outside the learned range.
    v.back().also_ok = {RuleId::LearnedAnomaly};
    add("vacuum_leak", "Intake leak: long-term fuel trim shifted +11%", {RuleId::FuelTrimDrift})
        .faults.ltft_shift = 11;
    // A large trim offset plus normal short-term swings can cross the lean threshold.
    v.back().also_ok = {RuleId::LeanUnderLoad};
    add("overheat", "Cooling failure 12 minutes into the drive", {RuleId::CoolantHigh})
        .faults.overheat_at_s = 12 * 60;
    add("alternator", "Charging fails 5 minutes into the drive", {RuleId::Charging})
        .faults.low_voltage_at_s = 5 * 60;
    add("thermostat_open", "Thermostat stuck open: never warms up", {RuleId::SlowWarmup})
        .faults.thermostat_open = true;
    return v;
}

} // namespace sim
