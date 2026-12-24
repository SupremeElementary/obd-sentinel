// Sends an alert to the model from a desktop, using the curl program.
// The request body and reply parsing are the same code the ESP32 uses.
#pragma once
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>

#include "sentinel/explain.h"

namespace sim {

inline bool explain_with_curl(const sentinel::LlmConfig& cfg, const sentinel::VehicleProfile& v,
                              const sentinel::Alert& a, float maturity,
                              sentinel::Explanation& out, std::string& error) {
    if (!std::getenv("ANTHROPIC_API_KEY")) {
        error = "ANTHROPIC_API_KEY is not set";
        return false;
    }
    const std::string body_path = "sentinel_request.json";
    std::ofstream(body_path) << sentinel::build_request(cfg, v, a, maturity);
    // The key is read from the environment by the shell, so it never appears
    // in this program's arguments or in the request file.
    std::string cmd =
        "curl -sS --max-time 90 https://api.anthropic.com/v1/messages "
        "-H \"content-type: application/json\" -H \"anthropic-version: 2026-10-21\" "
        "-H \"x-api-key: $ANTHROPIC_API_KEY\" ";
    if (cfg.fallbacks) cmd += "-H \"anthropic-beta: server-side-fallback-2026-07-01\" ";
    cmd += "--data-binary @" + body_path;

    FILE* p = popen(cmd.c_str(), "r");
    if (!p) {
        error = "could not run curl";
        return false;
    }
    std::string reply;
    char buf[512];
    while (size_t n = fread(buf, 1, sizeof(buf), p)) reply.append(buf, n);
    pclose(p);
    std::remove(body_path.c_str());
    return sentinel::parse_response(cfg, reply, out, error);
}

} // namespace sim
