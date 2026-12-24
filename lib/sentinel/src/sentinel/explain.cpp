#include "sentinel/explain.h"

#include <ArduinoJson.h>

namespace sentinel {

std::string system_prompt(const VehicleProfile& v) {
    std::string p =
        "You are the diagnostic voice of an onboard engine monitor. The monitor has learned "
        "how one specific car normally behaves and has just flagged a pattern in its live "
        "sensor data. Your reader is the driver, who may be at the wheel and will see your "
        "headline as a phone notification.\n\n"
        "Vehicle: ";
    p += v.name;
    p += ". ";
    p += v.description;
    p +=
        "\n\nYou will receive one alert as JSON. Each evidence item has the current value "
        "and, where the monitor has learned one, the normal value for this car at the same "
        "engine speed and load. Treat those numbers as the only facts you have: do not "
        "assume readings that are not listed.\n\n"
        "If knock_from_timing is true, the car did not report knock directly. The monitor "
        "inferred it because ignition timing is well below this car's learned normal, which "
        "can also come from traction control or a gear change, so word it as likely, not "
        "certain. If baseline_maturity is low, the car's normal is still being learned and "
        "comparisons deserve less weight.\n\n"
        "Write for someone who likes cars but is not a mechanic. Be specific to this engine "
        "where its known weak points fit the evidence. Keep the headline under 60 characters, "
        "the explanation to two or three sentences, at most three likely causes ordered most "
        "to least probable, and one action the driver can take now. Choose urgency "
        "stop_driving only when continuing risks engine damage.";
    return p;
}

static void put_alert(JsonObject o, const Alert& a) {
    o["rule"] = rule_key(a.rule);
    o["severity"] = to_string(a.severity);
    o["title"] = a.title;
    o["summary"] = a.summary;
    o["t_ms"] = a.t_ms;
    o["knock_from_timing"] = a.knock_from_timing;
    JsonArray ev = o["evidence"].to<JsonArray>();
    for (uint8_t i = 0; i < a.n_evidence; i++) {
        JsonObject e = ev.add<JsonObject>();
        e["label"] = a.evidence[i].label;
        e["unit"] = a.evidence[i].unit;
        e["value"] = std::round(a.evidence[i].value * 10.0f) / 10.0f;
        if (a.evidence[i].has_normal)
            e["normal_for_this_car"] = std::round(a.evidence[i].normal * 10.0f) / 10.0f;
    }
}

std::string alert_json(const Alert& a, const Explanation* ex) {
    JsonDocument doc;
    put_alert(doc.to<JsonObject>(), a);
    if (ex) {
        JsonObject x = doc["ai"].to<JsonObject>();
        x["headline"] = ex->headline;
        x["explanation"] = ex->explanation;
        x["action"] = ex->action;
        x["urgency"] = ex->urgency;
        JsonArray c = x["likely_causes"].to<JsonArray>();
        for (const auto& s : ex->likely_causes) c.add(s);
    }
    std::string out;
    serializeJson(doc, out);
    return out;
}

static const char* kFormatNote =
    "Reply with one JSON object and nothing else, with exactly these keys: headline "
    "(string), explanation (string), likely_causes (array of up to three strings), action "
    "(string), urgency (one of: monitor, service_soon, stop_driving).";

std::string build_request(const LlmConfig& cfg, const VehicleProfile& vehicle, const Alert& a,
                          float maturity) {
    JsonDocument user;
    put_alert(user["alert"].to<JsonObject>(), a);
    user["baseline_maturity"] = std::round(maturity * 100.0f) / 100.0f;
    std::string user_text;
    serializeJson(user, user_text);

    JsonDocument doc;
    doc["model"] = cfg.model;
    doc["max_tokens"] = cfg.max_tokens;

    if (cfg.provider == Provider::Anthropic) {
        doc["system"] = system_prompt(vehicle);
        JsonObject m = doc["messages"].add<JsonObject>();
        m["role"] = "user";
        m["content"] = user_text;

        JsonObject oc = doc["output_config"].to<JsonObject>();
        oc["effort"] = cfg.effort;
        // Structured output: the API guarantees the reply matches this schema,
        // so the device never has to cope with free-form text.
        JsonObject fmt = oc["format"].to<JsonObject>();
        fmt["type"] = "json_schema";
        JsonObject schema = fmt["schema"].to<JsonObject>();
        schema["type"] = "object";
        schema["additionalProperties"] = false;
        JsonObject props = schema["properties"].to<JsonObject>();
        props["headline"]["type"] = "string";
        props["explanation"]["type"] = "string";
        props["likely_causes"]["type"] = "array";
        props["likely_causes"]["items"]["type"] = "string";
        props["action"]["type"] = "string";
        props["urgency"]["type"] = "string";
        JsonArray en = props["urgency"]["enum"].to<JsonArray>();
        en.add("monitor");
        en.add("service_soon");
        en.add("stop_driving");
        JsonArray req = schema["required"].to<JsonArray>();
        for (const char* k : {"headline", "explanation", "likely_causes", "action", "urgency"})
            req.add(k);
        if (cfg.fallbacks) doc["fallbacks"] = "default";
    } else {
        JsonObject sys = doc["messages"].add<JsonObject>();
        sys["role"] = "system";
        sys["content"] = system_prompt(vehicle) + "\n\n" + kFormatNote;
        JsonObject m = doc["messages"].add<JsonObject>();
        m["role"] = "user";
        m["content"] = user_text;
    }
    std::string out;
    serializeJson(doc, out);
    return out;
}

static bool read_explanation(const std::string& text, Explanation& out, std::string& error) {
    // Tolerate text around the object (some providers wrap JSON in prose).
    const size_t a = text.find('{');
    const size_t b = text.rfind('}');
    if (a == std::string::npos || b == std::string::npos || b <= a) {
        error = "no JSON object in model reply";
        return false;
    }
    JsonDocument doc;
    if (deserializeJson(doc, text.substr(a, b - a + 1))) {
        error = "model reply is not valid JSON";
        return false;
    }
    if (!doc["headline"].is<const char*>() || !doc["explanation"].is<const char*>()) {
        error = "model reply is missing fields";
        return false;
    }
    out.headline = doc["headline"].as<std::string>();
    out.explanation = doc["explanation"].as<std::string>();
    out.action = doc["action"] | "";
    out.urgency = doc["urgency"] | "monitor";
    out.likely_causes.clear();
    for (JsonVariant v : doc["likely_causes"].as<JsonArray>())
        if (v.is<const char*>()) out.likely_causes.push_back(v.as<std::string>());
    return true;
}

bool parse_response(const LlmConfig& cfg, const std::string& body, Explanation& out,
                    std::string& error) {
    JsonDocument doc;
    if (deserializeJson(doc, body)) {
        error = "response is not JSON";
        return false;
    }
    if (doc["error"].is<JsonObject>()) {
        error = doc["error"]["message"] | "API error";
        return false;
    }
    if (cfg.provider == Provider::Anthropic) {
        // Anything but end_turn (max_tokens, refusal, schema_enforcement_failed)
        // means the content is not safe to use.
        const std::string stop = doc["stop_reason"] | "";
        if (stop != "end_turn") {
            error = "stop_reason: " + stop;
            return false;
        }
        std::string text;
        for (JsonObject block : doc["content"].as<JsonArray>())
            if (std::string(block["type"] | "") == "text") text = block["text"] | "";
        return read_explanation(text, out, error); // the last text block holds the JSON
    }
    const char* content = doc["choices"][0]["message"]["content"] | "";
    return read_explanation(content, out, error);
}

} // namespace sentinel
