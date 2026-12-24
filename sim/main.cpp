// Desktop simulator. Runs the same code as the ESP32 against a simulated car.
//
//   sim                      learn a baseline, then run every scenario
//   sim --no-uds             same, on a car that does not report knock directly
//   sim --scenario NAME      one scenario, with full alert detail
//   sim --trace FILE         also write a trace the dashboard can replay
//   sim --explain            send each alert to the configured model
//                            (needs ANTHROPIC_API_KEY and curl)
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>

#include "harness.h"
#include "llm_curl.h"
#include "sentinel/explain.h"

using namespace sentinel;

static std::string names(const std::set<RuleId>& rules) {
    if (rules.empty()) return "none";
    std::string out;
    for (RuleId r : rules) out += (out.empty() ? "" : ", ") + std::string(rule_key(r));
    return out;
}

static void print_alert(const Alert& a) {
    std::printf("    [%s] %s  (t = %u:%02u)\n", to_string(a.severity), a.title, a.t_ms / 60000,
                a.t_ms / 1000 % 60);
    for (uint8_t i = 0; i < a.n_evidence; i++) {
        const Evidence& e = a.evidence[i];
        if (e.has_normal)
            std::printf("        %-36s %7.1f %-5s (normal for this car: %.1f)\n", e.label, e.value,
                        e.unit, e.normal);
        else
            std::printf("        %-36s %7.1f %s\n", e.label, e.value, e.unit);
    }
}

static void write_trace(const std::string& path, const VehicleProfile& profile,
                        const sim::Scenario& sc, const sim::RunResult& r, const Baseline& b) {
    std::ofstream f(path);
    f << "{\"vehicle\":\"" << profile.name << "\",\"scenario\":\"" << sc.what
      << "\",\"simulated\":true,\"maturity\":" << r.maturity << ",\"drives\":" << b.drives
      << ",\"knock_source\":\"" << (r.direct_knock ? "direct" : "timing") << "\",\"cells\":[";
    bool first = true;
    for (int rb = 0; rb < kRpmBins; rb++)
        for (int lb = 0; lb < kLoadBins; lb++) {
            const Stat& t = b.cell(rb, lb, CellSig::Timing);
            if (!t.n) continue;
            char buf[64];
            std::snprintf(buf, sizeof(buf), "%s[%d,%d,%u,%s,%.1f]", first ? "" : ",", rb, lb, t.n,
                          b.ready(rb, lb, 40) ? "true" : "false", t.mean);
            f << buf;
            first = false;
        }
    f << "],\"context\":[";
    for (size_t k = 0; k < r.trace_ctx.size(); k++) {
        const Derived& d = r.trace_ctx[k];
        char buf[96];
        std::snprintf(buf, sizeof(buf), "%s[%d,%d,%s,%.1f,%.1f,%.1f]", k ? "," : "", d.rpm_bin,
                      d.load_bin, d.cell_ready ? "true" : "false",
                      d.normal[static_cast<size_t>(CellSig::Timing)],
                      d.normal[static_cast<size_t>(CellSig::Map)], d.knock);
        f << buf;
    }
    f << "],\"signals\":[";
    for (size_t i = 0; i < kSigCount; i++) {
        const SigInfo& si = info(static_cast<Sig>(i));
        f << (i ? "," : "") << "{\"key\":\"" << si.key << "\",\"label\":\"" << si.label
          << "\",\"unit\":\"" << si.unit << "\"}";
    }
    f << "],\"samples\":[";
    for (size_t k = 0; k < r.trace.size(); k++) {
        const Sample& s = r.trace[k];
        f << (k ? "," : "") << "[" << s.t_ms;
        for (size_t i = 0; i < kSigCount; i++) {
            char buf[24];
            if (s.has(static_cast<Sig>(i))) std::snprintf(buf, sizeof(buf), ",%.1f", s.v[i]);
            else std::snprintf(buf, sizeof(buf), ",null");
            f << buf;
        }
        f << "]";
    }
    f << "],\"alerts\":[";
    for (size_t k = 0; k < r.alerts.size(); k++) f << (k ? "," : "") << alert_json(r.alerts[k]);
    f << "]}\n";
}

int main(int argc, char** argv) {
    bool uds = true, explain = false;
    std::string only, trace;
    for (int i = 1; i < argc; i++) {
        if (!std::strcmp(argv[i], "--no-uds")) uds = false;
        else if (!std::strcmp(argv[i], "--explain")) explain = true;
        else if (!std::strcmp(argv[i], "--scenario") && i + 1 < argc) only = argv[++i];
        else if (!std::strcmp(argv[i], "--trace") && i + 1 < argc) trace = argv[++i];
        else {
            std::printf("usage: sim [--no-uds] [--scenario NAME] [--trace FILE] [--explain]\n");
            return 2;
        }
    }

    const VehicleProfile& profile = vw_gti_mk7();
    std::printf("OBD Sentinel simulator\nVehicle profile: %s\n", profile.name);
    std::printf("Knock source: %s\n\n", uds ? "direct (simulated car answers the VW knock requests)"
                                            : "inferred from ignition timing (standard OBD2 only)");

    Baseline learned;
    const size_t false_alerts = sim::learn_baseline(learned, profile, uds);
    Detector probe(learned);
    std::printf("Learning: 14 healthy drives, %u samples, %d operating-point cells learned, "
                "%zu alerts raised (expected 0)\n\n",
                learned.total_samples, learned.mature_cells(40), false_alerts);

    int failures = false_alerts ? 1 : 0;
    std::printf("%-18s %-58s %s\n", "SCENARIO", "WHAT HAPPENS", "RESULT");
    for (const sim::Scenario& sc : sim::scenarios()) {
        if (!only.empty() && only != sc.name) continue;
        Baseline b = learned; // every scenario starts from the same learned car
        sim::RunResult r = sim::run_drive(sc.spec, b, profile, uds, !trace.empty());
        const bool ok = sc.matches(r.rules());
        failures += !ok;
        std::printf("%-18s %-58s %s  alerts: %s\n", sc.name, sc.what, ok ? "PASS" : "FAIL",
                    names(r.rules()).c_str());
        if (!ok) std::printf("    expected: %s\n", names(sc.expect).c_str());
        if (!only.empty() || !ok)
            for (const Alert& a : r.alerts) print_alert(a);
        if (!trace.empty() && !only.empty()) write_trace(trace, profile, sc, r, b);

        if (explain) {
            LlmConfig cfg;
            for (const Alert& a : r.alerts) {
                Explanation ex;
                std::string err;
                if (sim::explain_with_curl(cfg, profile, a, r.maturity, ex, err)) {
                    std::printf("    AI: %s\n        %s\n        Do now: %s  [%s]\n",
                                ex.headline.c_str(), ex.explanation.c_str(), ex.action.c_str(),
                                ex.urgency.c_str());
                    for (const auto& c : ex.likely_causes) std::printf("        - %s\n", c.c_str());
                } else {
                    std::printf("    AI explanation unavailable: %s\n", err.c_str());
                }
            }
        }
    }
    std::printf("\n%s\n", failures ? "FAILED" : "All scenarios behaved as expected.");
    return failures ? 1 : 0;
}
