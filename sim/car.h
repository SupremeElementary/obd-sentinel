// A simulated car and a simulated ELM327 adapter plugged into it.
//
// The car is a deliberately simple physical model: enough to produce
// correlated, noisy, plausible sensor data and to inject faults on demand.
// It is NOT a calibrated model of a GTI. Its job is to exercise the real
// code path end to end: the same ELM327 driver, poller, baseline and rules
// that run on the ESP32 read this car through the same text protocol.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "sentinel/elm327.h"

namespace sim {

using sentinel::Sig;

struct Rng {
    uint32_t s;
    explicit Rng(uint32_t seed) : s(seed ? seed : 1) {}
    uint32_t next() {
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        return s;
    }
    float uniform() { return (next() >> 8) * (1.0f / 16777216.0f); }
    float range(float lo, float hi) { return lo + (hi - lo) * uniform(); }
    float noise(float amp) { return (uniform() + uniform() + uniform() - 1.5f) * amp * 1.33f; }
};

struct Faults {
    bool boost_leak = false;      // charge pipe leak: 30% of boost lost
    bool lean_under_load = false; // weak fuel pump: trims climb with load
    bool bad_fuel = false;        // knock under load regardless of intake temp
    float ltft_shift = 0;         // vacuum / PCV leak: long-term trim offset
    float overheat_at_s = -1;     // cooling failure starting at this time
    float low_voltage_at_s = -1;  // alternator failure starting at this time
    bool thermostat_open = false; // never reaches operating temperature
};

struct Segment {
    float dur_s, pedal, rpm, speed;
};

struct DriveSpec {
    uint32_t seed = 1;
    float minutes = 25;
    float ambient_c = 20;
    bool cold_start = true;
    bool traffic = false; // stop-and-go with long idles: heat-soaks the intake
    Faults faults;
};

inline std::vector<Segment> build_drive(const DriveSpec& spec) {
    Rng r(spec.seed * 7919u + 17u);
    std::vector<Segment> segs;
    float total = 0;
    auto push = [&](float d, float p, float rpm, float v) {
        segs.push_back({d, p, rpm, v});
        total += d;
    };
    auto wot_pull = [&](float v0) {
        push(2.0f, 1.0f, 3200, v0 + 10);
        push(2.5f, 1.0f, 4500, v0 + 30);
        push(2.5f, 1.0f, 5800, v0 + 50);
        push(5.0f, 0.0f, 1800, v0 + 20);
    };
    push(30, 0, 800, 0);
    while (total < spec.minutes * 60) {
        if (spec.traffic) {
            push(r.range(60, 90), 0, 780, 0);                             // sit in traffic
            push(r.range(10, 14), r.range(0.55f, 0.7f), r.range(2800, 3400), 60); // on-ramp
            if (r.uniform() < 0.5f) wot_pull(60);
            push(r.range(15, 25), r.range(0.18f, 0.26f), r.range(1900, 2400), 70);
            continue;
        }
        const float k = r.uniform();
        if (k < 0.16f) {
            push(r.range(15, 40), 0, 780, 0);
        } else if (k < 0.40f) {
            push(r.range(6, 10), r.range(0.35f, 0.55f), r.range(2200, 3400), r.range(40, 70));
        } else if (k < 0.72f) {
            push(r.range(30, 90), r.range(0.16f, 0.30f), r.range(1700, 2600), r.range(50, 115));
        } else if (k < 0.88f) {
            push(r.range(10, 25), r.range(0.45f, 0.70f), r.range(2500, 3500), r.range(100, 125));
        } else if (k < 0.95f) {
            wot_pull(r.range(60, 90));
        } else {
            push(5, 0, 1500, 30);
        }
    }
    return segs;
}

class Car {
  public:
    explicit Car(const DriveSpec& spec)
        : spec_(spec), segs_(build_drive(spec)), rng_(spec.seed * 104729u + 3u) {
        coolant_ = spec.cold_start ? spec.ambient_c + 2 : 88;
        iat_ = spec.ambient_c + 8;
        ltft_ = 1.5f + spec.faults.ltft_shift;
    }

    bool finished() const { return seg_ >= segs_.size(); }
    float time_s() const { return t_; }

    void step(float dt) {
        if (finished()) return;
        const Segment& g = segs_[seg_];
        const Faults& f = spec_.faults;
        auto approach = [&](float& x, float target, float tau) {
            x += (target - x) * std::min(1.0f, dt / tau);
        };
        approach(pedal_, g.pedal, 0.3f);
        approach(rpm_, g.rpm, 1.2f);
        approach(speed_, g.speed, 6.0f);

        // Boost builds with engine speed and lags the pedal.
        const float spool = std::clamp((rpm_ - 1500.0f) / 1500.0f, 0.0f, 1.0f);
        float boost_target = pedal_ > 0.5f ? (pedal_ - 0.5f) / 0.5f * 110.0f * spool : 0.0f;
        if (f.boost_leak) boost_target *= 0.7f;
        approach(boost_, boost_target, 0.8f);
        map_ = 32.0f + 136.0f * std::min(pedal_, 0.5f) + boost_;
        load_ = std::clamp(20.0f + 80.0f * std::pow(pedal_, 0.8f), 0.0f, 100.0f);
        if (f.boost_leak && pedal_ > 0.6f) load_ *= 0.9f;

        // Intake air: heat-soaks when slow, cools with airflow, warms under boost.
        const float rise = 6.0f + 22.0f * std::exp(-speed_ / 25.0f) + 14.0f * boost_ / 110.0f;
        approach(iat_, spec_.ambient_c + rise, 40.0f);

        float coolant_target = f.thermostat_open ? spec_.ambient_c + 38.0f : 92.0f;
        if (f.overheat_at_s >= 0 && t_ >= f.overheat_at_s) coolant_target = 124.0f;
        approach(coolant_, coolant_target, 150.0f);

        // Knock: grows with intake temperature under load; bad fuel adds more.
        knock_ = 0;
        if (load_ > 55.0f) {
            knock_ = std::max(0.0f, rng_.noise(0.3f));
            if (iat_ > 48.0f) knock_ += 0.25f * (iat_ - 48.0f) * load_ / 100.0f;
            if (f.bad_fuel) knock_ += 5.0f + rng_.noise(0.8f);
        }
        const float iat_pull = iat_ > 45.0f ? 0.15f * (iat_ - 45.0f) : 0.0f;
        timing_ = 28.0f - 0.22f * load_ + (rpm_ - 2000.0f) / 1000.0f * 2.0f - knock_ - iat_pull +
                  rng_.noise(0.5f);

        stft_wander_ += (rng_.noise(1.0f) - stft_wander_ * 0.05f) * dt;
        stft_ = stft_wander_ + rng_.noise(2.0f);
        if (f.lean_under_load && load_ > 60.0f) stft_ += 18.0f;

        maf_ = rpm_ / 60.0f * 1.2f * 0.8f * map_ / 100.0f * (1.0f + rng_.noise(0.02f));
        voltage_ = 14.1f + rng_.noise(0.15f);
        if (f.low_voltage_at_s >= 0 && t_ >= f.low_voltage_at_s) voltage_ = 11.4f + rng_.noise(0.1f);

        t_ += dt;
        seg_t_ += dt;
        if (seg_t_ >= g.dur_s) {
            seg_t_ = 0;
            seg_++;
        }
    }

    // What the engine computer would report for a signal. `cyl` selects a
    // cylinder for per-cylinder knock.
    float read(Sig s, int cyl = 0) {
        static const float cyl_gain[4] = {0.7f, 1.0f, 0.8f, 0.9f};
        switch (s) {
        case Sig::Rpm: return rpm_ + rng_.noise(15);
        case Sig::Load: return load_ + rng_.noise(1.0f);
        case Sig::Coolant: return coolant_;
        case Sig::Iat: return iat_;
        case Sig::Map: return map_ + rng_.noise(1.5f);
        case Sig::Timing: return timing_;
        case Sig::Stft: return stft_;
        case Sig::Ltft: return ltft_;
        case Sig::Speed: return std::max(0.0f, speed_);
        case Sig::Throttle: return 12.0f + 80.0f * pedal_;
        case Sig::Pedal: return 14.0f + 68.0f * pedal_; // raw sensor range, as on real cars
        case Sig::Maf: return maf_;
        case Sig::Ambient: return spec_.ambient_c;
        case Sig::Voltage: return voltage_;
        case Sig::KnockRetard: return knock_ * cyl_gain[cyl & 3];
        default: return 0;
        }
    }

  private:
    DriveSpec spec_;
    std::vector<Segment> segs_;
    Rng rng_;
    size_t seg_ = 0;
    float t_ = 0, seg_t_ = 0;
    float pedal_ = 0, rpm_ = 800, speed_ = 0, boost_ = 0, map_ = 35, load_ = 20;
    float iat_ = 25, coolant_ = 20, knock_ = 0, timing_ = 15, stft_ = 0, stft_wander_ = 0;
    float ltft_ = 1.5f, maf_ = 3, voltage_ = 14.1f;
};

struct SimClock : sentinel::Clock {
    uint32_t t = 0;
    uint32_t millis() override { return t; }
    void sleep_ms(uint32_t ms) override { t += ms; }
};

// Speaks the ELM327 text protocol on behalf of a Car.
class FakeElm : public sentinel::Transport {
  public:
    FakeElm(const sentinel::VehicleProfile& profile, SimClock& clock, bool supports_uds)
        : profile_(profile), clock_(clock), uds_(supports_uds) {}

    void attach(Car* car) { car_ = car; }

    bool write(const char* data, size_t n) override {
        for (size_t i = 0; i < n; i++) {
            if (data[i] == '\r') {
                clock_.t += 30; // one Bluetooth + CAN round trip
                out_ += respond(line_) + "\r\r>";
                line_.clear();
            } else if (data[i] != ' ' && data[i] != '\n') {
                line_.push_back(static_cast<char>(std::toupper(data[i])));
            }
        }
        return true;
    }

    int read(char* buf, size_t n) override {
        const size_t k = std::min(n, out_.size());
        std::copy(out_.begin(), out_.begin() + k, buf);
        out_.erase(0, k);
        return static_cast<int>(k);
    }

  private:
    std::string respond(const std::string& cmd) {
        if (cmd == "ATZ") return "\r\rELM327 v2.2 (simulated)";
        if (cmd.rfind("AT", 0) == 0) return "OK";
        if (!car_) return "UNABLE TO CONNECT";

        unsigned service = 0, id = 0;
        if (cmd.size() == 4 && std::sscanf(cmd.c_str(), "%2x%2x", &service, &id) == 2) {
        } else if (cmd.size() == 6 && std::sscanf(cmd.c_str(), "%2x%4x", &service, &id) == 2) {
        } else {
            return "?";
        }
        if (service == 0x22 && !uds_) return "7F2231"; // requestOutOfRange
        for (size_t i = 0; i < profile_.pid_count; i++) {
            const sentinel::PidDef& p = profile_.pids[i];
            if (p.service != service || p.id != id) continue;
            uint8_t data[4];
            const int cyl = p.sig == Sig::KnockRetard ? static_cast<int>(id - 0x200A) : 0;
            const size_t n = sentinel::encode_value(p.decode, car_->read(p.sig, cyl), data);
            char head[16];
            if (service == 0x22) std::snprintf(head, sizeof(head), "62%04X", id);
            else std::snprintf(head, sizeof(head), "%02X%02X", service + 0x40, id);
            std::string out = head;
            for (size_t b = 0; b < n; b++) {
                char hex[4];
                std::snprintf(hex, sizeof(hex), "%02X", data[b]);
                out += hex;
            }
            return out;
        }
        return "NO DATA";
    }

    const sentinel::VehicleProfile& profile_;
    SimClock& clock_;
    bool uds_;
    Car* car_ = nullptr;
    std::string line_, out_;
};

} // namespace sim
