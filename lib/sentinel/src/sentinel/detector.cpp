#include "sentinel/detector.h"

#include <algorithm>

namespace sentinel {

const char* to_string(Severity s) {
    switch (s) {
    case Severity::Critical: return "critical";
    case Severity::Warning: return "warning";
    default: return "info";
    }
}

const char* rule_key(RuleId r) {
    static const char* keys[kRuleCount] = {
        "heat_knock",      "knock",    "lean_under_load", "boost_low",      "coolant_high",
        "fuel_trim_drift", "charging", "slow_warmup",     "learned_anomaly"};
    return r < RuleId::Count ? keys[static_cast<size_t>(r)] : "unknown";
}

void Alert::add(const char* label, const char* unit, float value) {
    if (n_evidence >= 6) return;
    evidence[n_evidence++] = Evidence{label, unit, value, 0, false};
}

void Alert::add(const char* label, const char* unit, float value, float normal) {
    if (n_evidence >= 6) return;
    evidence[n_evidence++] = Evidence{label, unit, value, normal, true};
}

Detector::Detector(Baseline& baseline, Config cfg) : base_(baseline), cfg_(cfg) {}

void Detector::start_drive(uint32_t t_ms) {
    drive_start_ms_ = t_ms;
    drive_open_ = true;
    have_prev_ = false;
    wot_ms_ = 0;
    start_coolant_ = NAN;
    warmup_logged_ = false;
    base_.drives++;
    for (auto& r : rules_) {
        r.active_ms = 0;
        r.clear_ms = 0;
        r.fired = false;
    }
}

float Detector::maturity() const {
    // A daily driver spends nearly all its time in about a dozen cells.
    return std::min(1.0f, base_.mature_cells(cfg_.min_cell_samples) / 12.0f);
}

void Detector::derive(const Sample& s, uint32_t dt) {
    Derived d;
    d.running = true;
    const float rpm = s.get(Sig::Rpm);
    const float load = s.get(Sig::Load, 0);
    d.rpm_bin = Baseline::rpm_bin(rpm);
    d.load_bin = Baseline::load_bin(load);
    d.warm = s.get(Sig::Coolant, 0) >= 70.0f;
    d.steady = have_prev_ && std::fabs(rpm - prev_.get(Sig::Rpm)) <= 300.0f &&
               std::fabs(load - prev_.get(Sig::Load, load)) <= 15.0f;

    // "Floored" is learned per car: pedal sensors rarely read a clean 0-100.
    if (s.has(Sig::Pedal)) base_.pedal_max = std::max(base_.pedal_max, s.get(Sig::Pedal));
    if (s.has(Sig::Pedal) && base_.pedal_max >= 60.0f)
        d.wot = s.get(Sig::Pedal) >= 0.92f * base_.pedal_max;
    else
        d.wot = s.get(Sig::Throttle, 0) >= 85.0f && load >= 70.0f;
    wot_ms_ = d.wot ? wot_ms_ + dt : 0;

    d.cell_ready = base_.ready(d.rpm_bin, d.load_bin, cfg_.min_cell_samples);
    for (size_t i = 0; i < kCellSigCount; i++) {
        const CellSig c = static_cast<CellSig>(i);
        const Stat& st = base_.cell(d.rpm_bin, d.load_bin, c);
        d.normal[i] = st.mean;
        if (d.cell_ready && st.n >= cfg_.min_cell_samples && s.has(to_sig(c)))
            d.z[i] = (s.get(to_sig(c)) - st.mean) / std::max(st.sd(), sd_floor(c));
    }

    // Knock evidence. Prefer the engine computer's own per-cylinder retard.
    // Without it, fall back to what any OBD2 car reports: ignition timing
    // sitting well below what this car normally runs at this speed and load.
    const size_t ti = static_cast<size_t>(CellSig::Timing);
    if (s.has(Sig::KnockRetard)) {
        d.knock = s.get(Sig::KnockRetard);
    } else if (s.has(Sig::Timing) && d.cell_ready && d.steady && d.z[ti] <= -2.5f) {
        d.knock = d.normal[ti] - s.get(Sig::Timing);
        d.knock_from_timing = true;
    }

    if (s.has(Sig::Iat)) {
        const float iat = s.get(Sig::Iat);
        d.iat_hot = iat >= cfg_.iat_hot_c ||
                    (s.has(Sig::Ambient) && iat - s.get(Sig::Ambient) >= cfg_.iat_rise_hot_c);
    }
    d.trim_total = s.get(Sig::Stft, 0) + s.get(Sig::Ltft, 0);
    d_ = d;
}

uint32_t Detector::hold_ms(RuleId r) const {
    switch (r) {
    case RuleId::HeatKnock: return 3000;
    case RuleId::Knock: return 4000;
    case RuleId::LeanUnderLoad: return 3000;
    case RuleId::BoostLow: return 1500;
    case RuleId::CoolantHigh: return 20000;
    case RuleId::FuelTrimDrift: return 120000;
    case RuleId::Charging: return 60000;
    case RuleId::SlowWarmup: return 0;
    default: return 15000;
    }
}

bool Detector::condition(RuleId r, const Sample& s) const {
    const float load = s.get(Sig::Load, 0);
    const uint32_t drive_ms = s.t_ms - drive_start_ms_;

    // A car that always shows a little retard needs more of it to be news.
    const Stat& kn = base_.cell(d_.rpm_bin, d_.load_bin, CellSig::Knock);
    const float learned_knock = (d_.cell_ready && kn.n >= cfg_.min_cell_samples && !d_.knock_from_timing)
                                    ? kn.mean + 2.0f : 0.0f;
    const float margin = d_.knock_from_timing ? cfg_.timing_proxy_extra_deg : 0.0f;

    switch (r) {
    case RuleId::HeatKnock:
        return d_.iat_hot && load >= cfg_.knock_min_load &&
               d_.knock >= std::max(cfg_.knock_deg + margin, learned_knock);
    case RuleId::Knock:
        return !d_.iat_hot && load >= cfg_.knock_min_load &&
               d_.knock >= std::max(cfg_.knock_cold_deg + margin, learned_knock);
    case RuleId::LeanUnderLoad:
        return s.has(Sig::Stft) && s.has(Sig::Ltft) && load >= cfg_.lean_min_load &&
               d_.trim_total >= cfg_.lean_trim_pct;
    case RuleId::BoostLow: {
        const Stat& st = base_.wot_map[d_.rpm_bin];
        if (!d_.wot || wot_ms_ < 1500 || !s.has(Sig::Map) || st.n < 12) return false;
        if (s.get(Sig::Rpm) < cfg_.boost_min_rpm) return false;
        return st.mean - s.get(Sig::Map) >=
               std::max(cfg_.boost_deficit_kpa, 3.0f * std::max(st.sd(), 3.0f));
    }
    case RuleId::CoolantHigh: {
        if (!s.has(Sig::Coolant)) return false;
        const float t = s.get(Sig::Coolant);
        const Stat& st = base_.scalar(Scalar::CoolantWarm);
        if (t >= cfg_.coolant_abs_c) return true;
        return st.n >= 200 && t >= st.mean + std::max(cfg_.coolant_over_c, 4.0f * st.sd());
    }
    case RuleId::FuelTrimDrift: {
        const Stat& st = base_.scalar(Scalar::Ltft);
        return d_.warm && s.has(Sig::Ltft) && st.n >= 300 &&
               std::fabs(s.get(Sig::Ltft) - st.mean) >= cfg_.ltft_shift_pct;
    }
    case RuleId::Charging: {
        if (!s.has(Sig::Voltage) || drive_ms < 60000) return false;
        const float v = s.get(Sig::Voltage);
        return v < cfg_.volt_low || v > cfg_.volt_high;
    }
    case RuleId::SlowWarmup: {
        const Stat& st = base_.scalar(Scalar::WarmupSecs);
        if (std::isnan(start_coolant_) || start_coolant_ >= 40.0f || st.n < 3) return false;
        if (!s.has(Sig::Coolant) || s.get(Sig::Coolant) >= 75.0f) return false;
        return drive_ms / 1000.0f > std::max(1.6f * st.mean, st.mean + 300.0f);
    }
    case RuleId::LearnedAnomaly: {
        if (!d_.warm || !d_.steady || !d_.cell_ready) return false;
        if (condition(RuleId::LeanUnderLoad, s)) return false; // already explained
        for (CellSig c : {CellSig::Map, CellSig::Maf, CellSig::Stft})
            if (std::fabs(d_.z[static_cast<size_t>(c)]) >= cfg_.anomaly_z) return true;
        return false;
    }
    default: return false;
    }
}

void Detector::fill(Alert& a, RuleId r, const Sample& s) const {
    a.rule = r;
    a.t_ms = s.t_ms;
    a.snapshot = s;
    a.knock_from_timing = d_.knock_from_timing;
    const size_t ti = static_cast<size_t>(CellSig::Timing);
    const size_t mi = static_cast<size_t>(CellSig::Map);

    auto common = [&]() {
        a.add("Engine speed", "rpm", s.get(Sig::Rpm));
        a.add("Engine load", "%", s.get(Sig::Load, 0));
    };
    auto knock_evidence = [&]() {
        if (d_.knock_from_timing)
            a.add("Timing pulled vs this car's normal", "deg", d_.knock);
        else
            a.add("Knock retard", "deg", d_.knock,
                  base_.cell(d_.rpm_bin, d_.load_bin, CellSig::Knock).mean);
        if (s.has(Sig::Timing)) {
            if (d_.cell_ready) a.add("Ignition timing", "deg", s.get(Sig::Timing), d_.normal[ti]);
            else a.add("Ignition timing", "deg", s.get(Sig::Timing));
        }
        if (s.has(Sig::Iat)) a.add("Intake air temp", "C", s.get(Sig::Iat));
        if (s.has(Sig::Ambient)) a.add("Ambient temp", "C", s.get(Sig::Ambient));
        common();
    };

    switch (r) {
    case RuleId::HeatKnock:
        a.severity = Severity::Warning;
        a.title = "Engine pulling timing in hot intake air";
        a.summary = "Intake air is hot and the engine computer is retarding ignition timing "
                    "under load. Power is down and the engine is working near its knock limit. "
                    "Ease off, avoid full throttle, and let the intake cool with steady airflow.";
        knock_evidence();
        break;
    case RuleId::Knock:
        a.severity = Severity::Warning;
        a.title = "Engine pulling timing under load";
        a.summary = "The engine computer is retarding ignition timing under load although "
                    "intake air is not hot. Common causes are low-octane or poor fuel, worn "
                    "spark plugs or coils, and carbon build-up. Avoid full throttle until checked.";
        knock_evidence();
        break;
    case RuleId::LeanUnderLoad:
        a.severity = Severity::Critical;
        a.title = "Running lean under load";
        a.summary = "Fuel trims are adding a large amount of fuel at high load, which means the "
                    "engine is not getting the fuel it expects. Running lean under boost can "
                    "damage the engine. Back off and have fuel delivery checked.";
        a.add("Short-term fuel trim", "%", s.get(Sig::Stft));
        a.add("Long-term fuel trim", "%", s.get(Sig::Ltft), base_.scalar(Scalar::Ltft).mean);
        a.add("Combined trim", "%", d_.trim_total);
        common();
        break;
    case RuleId::BoostLow:
        a.severity = Severity::Warning;
        a.title = "Less boost than this car normally makes";
        a.summary = "At full throttle the manifold pressure is well below what this car "
                    "usually reaches at this engine speed. Likely causes are a boost leak, a "
                    "wastegate or diverter valve problem, or a failing turbo control component.";
        a.add("Manifold pressure", "kPa", s.get(Sig::Map), base_.wot_map[d_.rpm_bin].mean);
        common();
        if (s.has(Sig::Iat)) a.add("Intake air temp", "C", s.get(Sig::Iat));
        break;
    case RuleId::CoolantHigh:
        a.severity = Severity::Critical;
        a.title = "Running hotter than normal";
        a.summary = "Coolant temperature is above this car's normal operating range. Reduce "
                    "load, turn the cabin heat to full, and stop safely if it keeps climbing.";
        if (base_.scalar(Scalar::CoolantWarm).n >= 200)
            a.add("Coolant temp", "C", s.get(Sig::Coolant), base_.scalar(Scalar::CoolantWarm).mean);
        else
            a.add("Coolant temp", "C", s.get(Sig::Coolant));
        common();
        if (s.has(Sig::Speed)) a.add("Speed", "km/h", s.get(Sig::Speed));
        break;
    case RuleId::FuelTrimDrift:
        a.severity = Severity::Warning;
        a.title = "Fuel trim has drifted";
        a.summary = "Long-term fuel trim has moved well away from where it normally sits on "
                    "this car. Positive drift usually means unmetered air (vacuum or PCV leak); "
                    "negative drift points at a dirty airflow sensor or a leaking injector.";
        a.add("Long-term fuel trim", "%", s.get(Sig::Ltft), base_.scalar(Scalar::Ltft).mean);
        if (s.has(Sig::Stft)) a.add("Short-term fuel trim", "%", s.get(Sig::Stft));
        common();
        break;
    case RuleId::Charging:
        a.severity = Severity::Warning;
        a.title = "Charging voltage out of range";
        a.summary = "System voltage has been outside the normal range with the engine running. "
                    "Check the battery and alternator.";
        a.add("System voltage", "V", s.get(Sig::Voltage), base_.scalar(Scalar::VoltageRun).mean);
        common();
        break;
    case RuleId::SlowWarmup:
        a.severity = Severity::Info;
        a.title = "Engine slow to warm up";
        a.summary = "The engine is taking much longer than usual to reach operating "
                    "temperature. A thermostat stuck open is the usual cause.";
        a.add("Minutes since start", "min", (s.t_ms - drive_start_ms_) / 60000.0f,
              base_.scalar(Scalar::WarmupSecs).mean / 60.0f);
        a.add("Coolant temp", "C", s.get(Sig::Coolant));
        if (s.has(Sig::Ambient)) a.add("Ambient temp", "C", s.get(Sig::Ambient));
        break;
    default: {
        a.severity = Severity::Info;
        a.title = "Unusual reading for this car";
        a.summary = "A reading is far outside what this car normally shows at this engine "
                    "speed and load. No specific fault pattern matched.";
        CellSig worst = CellSig::Map;
        for (CellSig c : {CellSig::Maf, CellSig::Stft})
            if (std::fabs(d_.z[static_cast<size_t>(c)]) > std::fabs(d_.z[static_cast<size_t>(worst)]))
                worst = c;
        const SigInfo& si = info(to_sig(worst));
        a.add(si.label, si.unit, s.get(to_sig(worst)), d_.normal[static_cast<size_t>(worst)]);
        if (worst != CellSig::Map && s.has(Sig::Map))
            a.add("Manifold pressure", "kPa", s.get(Sig::Map), d_.normal[mi]);
        common();
        break;
    }
    }
}

void Detector::learn(const Sample& s, bool anything_wrong) {
    base_.total_samples++;
    const uint32_t drive_ms = s.t_ms - drive_start_ms_;

    if (s.has(Sig::Coolant)) {
        const float t = s.get(Sig::Coolant);
        if (std::isnan(start_coolant_)) start_coolant_ = t;
        if (!warmup_logged_ && start_coolant_ < 40.0f && t >= 75.0f) {
            base_.scalar(Scalar::WarmupSecs).add(drive_ms / 1000.0f, 30);
            warmup_logged_ = true;
        }
    }
    // Never learn from a sample that looks wrong, or the fault becomes "normal".
    if (anything_wrong || !d_.warm) return;

    if (s.has(Sig::Voltage) && drive_ms >= 30000) base_.scalar(Scalar::VoltageRun).add(s.get(Sig::Voltage));
    if (s.has(Sig::Coolant) && drive_ms >= 600000)
        base_.scalar(Scalar::CoolantWarm).add(s.get(Sig::Coolant), 5000);
    if (s.has(Sig::Ltft)) {
        Stat& st = base_.scalar(Scalar::Ltft);
        if (st.n < 300 || std::fabs(s.get(Sig::Ltft) - st.mean) < 4.0f) st.add(s.get(Sig::Ltft), 5000);
    }
    if (s.has(Sig::Iat) && s.has(Sig::Ambient)) {
        const float v = s.get(Sig::Speed, 0);
        const Scalar which = v < 15 ? Scalar::IatRiseSlow : v < 60 ? Scalar::IatRiseMid : Scalar::IatRiseFast;
        base_.scalar(which).add(s.get(Sig::Iat) - s.get(Sig::Ambient));
    }
    if (d_.wot && wot_ms_ >= 1500 && s.has(Sig::Map)) {
        Stat& st = base_.wot_map[d_.rpm_bin];
        if (st.n < 12 || std::fabs(s.get(Sig::Map) - st.mean) <= 2.5f * std::max(st.sd(), 3.0f))
            st.add(s.get(Sig::Map), 300);
    }
    if (!d_.steady) return;
    base_.visit(d_.rpm_bin, d_.load_bin);
    for (size_t i = 0; i < kCellSigCount; i++) {
        const CellSig c = static_cast<CellSig>(i);
        if (!s.has(to_sig(c))) continue;
        Stat& st = base_.cell(d_.rpm_bin, d_.load_bin, c);
        if (d_.cell_ready && std::fabs(d_.z[i]) >= 4.0f) continue; // outlier
        st.add(s.get(to_sig(c)));
    }
}

size_t Detector::update(const Sample& s, Alert* out, size_t cap) {
    if (!s.has(Sig::Rpm) || s.get(Sig::Rpm) < 400.0f) {
        d_ = Derived();
        drive_open_ = false;
        have_prev_ = false;
        return 0;
    }
    if (!drive_open_) start_drive(s.t_ms);
    const uint32_t dt = have_prev_ ? std::min<uint32_t>(s.t_ms - prev_.t_ms, 3000) : 0;
    derive(s, dt);

    size_t n = 0;
    bool anything_wrong = false;
    for (size_t i = 0; i < kRuleCount; i++) {
        const RuleId r = static_cast<RuleId>(i);
        RuleState& st = rules_[i];
        if (condition(r, s)) {
            anything_wrong = true;
            st.active_ms += dt;
            st.clear_ms = 0;
            const bool cooled = !st.ever || s.t_ms - st.last_fire_ms >= cfg_.cooldown_ms;
            if (!st.fired && cooled && st.active_ms >= hold_ms(r) && n < cap) {
                fill(out[n++], r, s);
                st.fired = true;
                st.ever = true;
                st.last_fire_ms = s.t_ms;
            }
        } else {
            st.clear_ms += dt;
            if (st.clear_ms >= 2000) st.active_ms = 0; // ride through one missed sample
            if (st.clear_ms >= 30000) st.fired = false;
        }
    }
    // Pulled timing is suspicious even before a rule's hold time has passed.
    if (d_.knock >= cfg_.knock_deg || (d_.knock_from_timing && d_.knock > 0)) anything_wrong = true;

    learn(s, anything_wrong);
    prev_ = s;
    have_prev_ = true;
    return n;
}

} // namespace sentinel
