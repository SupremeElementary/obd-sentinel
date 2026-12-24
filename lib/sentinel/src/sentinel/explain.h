// The "explain it to the driver" step.
//
// Detection happens on the device. When an alert fires and there is an
// internet connection, the alert and its evidence are sent to a language
// model, which returns a short plain-English explanation. This file builds
// that request and reads the reply; it does no networking itself.
#pragma once
#include <string>
#include <vector>

#include "sentinel/detector.h"
#include "sentinel/pids.h"

namespace sentinel {

enum class Provider : uint8_t {
    Anthropic,        // Claude, Messages API
    OpenAICompatible  // any /chat/completions endpoint (Meta Muse, OpenRouter, ...)
};

struct LlmConfig {
    Provider provider = Provider::Anthropic;
    std::string model = "claude-opus-5-6";
    std::string effort = "medium"; // Anthropic only: low | medium | high
    int max_tokens = 4000;         // includes the model's thinking
    bool fallbacks = true;         // Anthropic only: server-side refusal fallback
};

struct Explanation {
    std::string headline;     // fits a phone notification
    std::string explanation;  // two or three sentences
    std::vector<std::string> likely_causes;
    std::string action;
    std::string urgency;      // monitor | service_soon | stop_driving
};

std::string system_prompt(const VehicleProfile& vehicle);
// The alert and its evidence as JSON. Also what the dashboard shows.
std::string alert_json(const Alert& a, const Explanation* ex = nullptr);
// Full HTTP request body for the configured provider.
std::string build_request(const LlmConfig& cfg, const VehicleProfile& vehicle, const Alert& a,
                          float baseline_maturity);
// Read the provider's HTTP response body. On failure `error` says why.
bool parse_response(const LlmConfig& cfg, const std::string& body, Explanation& out,
                    std::string& error);

} // namespace sentinel
