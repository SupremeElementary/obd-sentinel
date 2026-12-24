#include "net.h"

#include <HTTPClient.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <time.h>

#include <utility>
#include <vector>

#include "ca_roots.h"
#include "settings.h"

namespace net {

using Headers = std::vector<std::pair<const char*, String>>;

void begin() {
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.setHostname("obd-sentinel");
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    configTime(0, 0, "pool.ntp.org", "time.google.com");
}

bool online() {
    // Certificates cannot be checked until the clock is roughly right.
    return WiFi.status() == WL_CONNECTED && time(nullptr) > 1700000000;
}

String ip() { return WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : String(); }

bool llm_configured() { return strlen(LLM_API_KEY) > 0; }

static int post(const String& url, const Headers& headers, const String& body, String& reply,
                uint16_t timeout_ms) {
    WiFiClientSecure tls;
    tls.setCACert(CA_ROOTS); // verify the server; never setInsecure()
    HTTPClient http;
    http.setTimeout(timeout_ms);
    http.setConnectTimeout(10000);
    if (!http.begin(tls, url)) return -1;
    for (const auto& h : headers) http.addHeader(h.first, h.second);
    const int code = http.POST(body);
    if (code > 0) reply = http.getString();
    http.end();
    return code;
}

bool push(const String& title, const String& body, int priority, const char* tags) {
    if (strlen(NTFY_TOPIC) == 0 || !online()) return false;
    String reply;
    const String url = String(NTFY_SERVER) + "/" + NTFY_TOPIC;
    Headers headers = {{"Title", title}, {"Priority", String(priority)}, {"Tags", tags}};
    if (ip().length()) headers.push_back({"Click", "http://" + ip() + "/"});
    const int code = post(url, headers, body, reply, 15000);
    if (code != 200) Serial.printf("[push] failed, HTTP %d\n", code);
    return code == 200;
}

bool explain(const sentinel::VehicleProfile& vehicle, const sentinel::Alert& alert,
             float maturity, sentinel::Explanation& out, std::string& error) {
    if (!llm_configured()) {
        error = "no API key configured";
        return false;
    }
    if (!online()) {
        error = "offline";
        return false;
    }
    sentinel::LlmConfig cfg;
    cfg.provider = LLM_PROVIDER;
    cfg.model = LLM_MODEL;

    const bool anthropic = cfg.provider == sentinel::Provider::Anthropic;
    const String url = String(LLM_BASE_URL) + (anthropic ? "/messages" : "/chat/completions");

    // Two attempts: the second drops the optional beta fallback feature, in
    // case the API no longer accepts it in this form.
    for (int attempt = 0; attempt < 2; attempt++) {
        Headers headers = {{"content-type", "application/json"}};
        if (anthropic) {
            headers.push_back({"x-api-key", LLM_API_KEY});
            headers.push_back({"anthropic-version", "2026-10-21"});
            if (cfg.fallbacks) headers.push_back({"anthropic-beta", "server-side-fallback-2026-07-01"});
        } else {
            headers.push_back({"Authorization", String("Bearer ") + LLM_API_KEY});
        }
        const std::string body = sentinel::build_request(cfg, vehicle, alert, maturity);
        String reply;
        const int code = post(url, headers, String(body.c_str()), reply, 60000);
        if (code == 200) return sentinel::parse_response(cfg, std::string(reply.c_str()), out, error);

        Serial.printf("[llm] HTTP %d: %s\n", code, reply.substring(0, 300).c_str());
        error = "HTTP " + std::string(String(code).c_str());
        if (code == 400 && anthropic && cfg.fallbacks) {
            cfg.fallbacks = false;
            continue;
        }
        break;
    }
    return false;
}

} // namespace net
