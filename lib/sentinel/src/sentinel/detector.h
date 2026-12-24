// Turns a stream of Samples into Alerts.
//
// Each sample is (1) put in context against the learned baseline, (2) run
// through a set of rules that look at combinations of readings, and (3) used
// to keep learning, provided nothing looked wrong.
#pragma once
#include "sentinel/baseline.h"

namespace sentinel {

enum class Severity : uint8_t { Info, Warning, Critical };
const char* to_string(Severity s);

enum class RuleId : uint8_t {
    HeatKnock,      // timing being pulled while intake air is hot
    Knock,          // timing being pulled with normal intake temps
    LeanUnderLoad,  // fuel trims adding a lot of fuel at high load
    BoostLow,       // less manifold pressure at full throttle than this car makes
    CoolantHigh,    // running hotter than this car normally does
    FuelTrimDrift,  // long-term trim has moved away from its learned value
    Charging,       // system voltage out of range with the engine running
    SlowWarmup,     // taking far longer than usual to reach temperature
    LearnedAnomaly, // a reading far outside the learned range for this operating point
    Count
};
constexpr size_t kRuleCount = static_cast<size_t>(RuleId::Count);
const char* rule_key(RuleId r);

struct Evidence {
    const char* label = "";
    const char* unit = "";
    float value = 0;
    float normal = 0;        // learned value for this car, when has_normal
    bool has_normal = false;
};

struct Alert {
    RuleId rule = RuleId::Count;
    Severity severity = Severity::Info;
    uint32_t t_ms = 0;
    const char* title = "";
    const char* summary = "";  // built-in plain-English text, used when offline
    Evidence evidence[6];
    uint8_t n_evidence = 0;
    Sample snapshot;
    bool knock_from_timing = false; // knock inferred from timing, not read directly

    void add(const char* label, const char* unit, float value);
    void add(const char* label, const char* unit, float value, float normal);
};

// Thresholds. Defaults are conservative starting points chosen from general
// engine behaviour, not tuned on a real GTI. Expect to adjust them.
struct Config {
    uint16_t min_cell_samples = 40;   // before a cell is trusted
    float knock_deg = 3.0f;           // retard that counts as "pulling timing"
    float knock_cold_deg = 4.0f;      // same, when intake air is not hot
    // Extra margin when knock is inferred from timing: the engine computer
    // also trims timing for intake temperature alone, which is not knock.
    float timing_proxy_extra_deg = 1.5f;
    float iat_hot_c = 50.0f;          // intake temp considered hot, absolute
    float iat_rise_hot_c = 25.0f;     // or this far above ambient
    float knock_min_load = 50.0f;
    float lean_trim_pct = 15.0f;      // STFT + LTFT
    float lean_min_load = 70.0f;
    float boost_deficit_kpa = 15.0f;
    float boost_min_rpm = 2500.0f;
    float coolant_abs_c = 115.0f;
    float coolant_over_c = 10.0f;     // above this car's learned warm temperature
    float ltft_shift_pct = 8.0f;
    float volt_low = 11.8f;
    float volt_high = 15.3f;
    float anomaly_z = 4.5f;
    uint32_t cooldown_ms = 10 * 60 * 1000; // quiet time after a rule fires
};

// One sample, in context. Exposed so the dashboard can show it.
struct Derived {
    bool running = false;
    bool warm = false;
    bool steady = false;
    bool wot = false;
    int rpm_bin = 0, load_bin = 0;
    bool cell_ready = false;
    float z[kCellSigCount] = {};      // deviation from the cell, in standard deviations
    float normal[kCellSigCount] = {}; // the cell's learned mean
    float knock = 0;                  // degrees of timing being pulled
    bool knock_from_timing = false;
    bool iat_hot = false;
    float trim_total = 0;
};

class Detector {
  public:
    explicit Detector(Baseline& baseline, Config cfg = Config());

    // Feed one sample. Writes any new alerts to `out` and returns how many.
    size_t update(const Sample& s, Alert* out, size_t cap);

    // Call when the engine starts (or the link comes back after a stop).
    void start_drive(uint32_t t_ms);

    const Derived& derived() const { return d_; }
    const Baseline& baseline() const { return base_; }
    const Config& config() const { return cfg_; }
    // 0..1: how much of the everyday operating range has been learned.
    float maturity() const;

  private:
    struct RuleState {
        uint32_t active_ms = 0;
        uint32_t clear_ms = 0;
        uint32_t last_fire_ms = 0;
        bool fired = false;  // latched until the condition clears
        bool ever = false;
    };

    void derive(const Sample& s, uint32_t dt);
    void learn(const Sample& s, bool anything_wrong);
    bool condition(RuleId r, const Sample& s) const;
    uint32_t hold_ms(RuleId r) const;
    void fill(Alert& a, RuleId r, const Sample& s) const;

    Baseline& base_;
    Config cfg_;
    Derived d_;
    RuleState rules_[kRuleCount];
    Sample prev_;
    bool have_prev_ = false;
    uint32_t drive_start_ms_ = 0;
    uint32_t wot_ms_ = 0;
    float start_coolant_ = NAN;
    bool warmup_logged_ = false;
    bool drive_open_ = false;
};

} // namespace sentinel
