// Unit and scenario tests. Run with:  pio test -e native
#include <unity.h>

#include <ArduinoJson.h>
#include <cstring>

#include "harness.h"
#include "sentinel/explain.h"

using namespace sentinel;

void setUp() {}
void tearDown() {}

// ------------------------------------------------------------ decoding

static void test_decode_known_values() {
    float v;
    const uint8_t rpm[] = {0x1A, 0xF8};
    TEST_ASSERT_TRUE(decode_value(Decode::U16_Quarter, rpm, 2, v));
    TEST_ASSERT_EQUAL_FLOAT(1726.0f, v);
    const uint8_t coolant[] = {0x7B};
    decode_value(Decode::U8_Minus40, coolant, 1, v);
    TEST_ASSERT_EQUAL_FLOAT(83.0f, v);
    const uint8_t trim[] = {0x90};
    decode_value(Decode::U8_Trim, trim, 1, v);
    TEST_ASSERT_EQUAL_FLOAT(12.5f, v);
    const uint8_t timing[] = {0x9C};
    decode_value(Decode::U8_HalfMinus64, timing, 1, v);
    TEST_ASSERT_EQUAL_FLOAT(14.0f, v);
    const uint8_t retard[] = {0xFE, 0xD4}; // -300 -> 3.00 degrees of retard
    decode_value(Decode::S16_Hundredth_Abs, retard, 2, v);
    TEST_ASSERT_EQUAL_FLOAT(3.0f, v);
    TEST_ASSERT_FALSE(decode_value(Decode::U16_Quarter, rpm, 1, v)); // too short
}

static void test_encode_decode_round_trip() {
    struct Case { Decode d; float v; float tol; };
    const Case cases[] = {
        {Decode::U8, 143, 0.5f}, {Decode::U8_Percent, 63.5f, 0.3f}, {Decode::U8_Minus40, 92, 0.5f},
        {Decode::U8_Trim, -7.8f, 0.5f}, {Decode::U8_HalfMinus64, 11.5f, 0.3f},
        {Decode::U16_Quarter, 3121.5f, 0.3f}, {Decode::U16_Hundredth, 41.27f, 0.01f},
        {Decode::U16_Thousandth, 14.127f, 0.001f}, {Decode::S16_Hundredth_Abs, 4.25f, 0.01f}};
    for (const Case& c : cases) {
        uint8_t buf[4];
        float back;
        const size_t n = encode_value(c.d, c.v, buf);
        TEST_ASSERT_TRUE(decode_value(c.d, buf, n, back));
        TEST_ASSERT_FLOAT_WITHIN(c.tol, c.v, back);
    }
}

// ------------------------------------------------------------ ELM327 replies

static void test_parse_reply() {
    std::vector<uint8_t> d;
    TEST_ASSERT_TRUE(Elm327::parse_reply("410C1AF8\r\r", 0x01, 0x0C, d) == ElmResult::Ok);
    TEST_ASSERT_EQUAL(2, d.size());
    TEST_ASSERT_EQUAL_HEX8(0x1A, d[0]);
    // Adapters that ignore ATS0 send spaces.
    TEST_ASSERT_TRUE(Elm327::parse_reply("41 0C 1A F8\r", 0x01, 0x0C, d) == ElmResult::Ok);
    // First request after connecting.
    TEST_ASSERT_TRUE(Elm327::parse_reply("SEARCHING...\r41057B\r", 0x01, 0x05, d) == ElmResult::Ok);
    TEST_ASSERT_EQUAL_HEX8(0x7B, d[0]);
    // UDS positive and negative responses.
    TEST_ASSERT_TRUE(Elm327::parse_reply("62200AFED4\r", 0x22, 0x200A, d) == ElmResult::Ok);
    TEST_ASSERT_EQUAL(2, d.size());
    TEST_ASSERT_TRUE(Elm327::parse_reply("7F2231\r", 0x22, 0x200A, d) == ElmResult::Negative);
    // A reply to a different request must not be accepted.
    TEST_ASSERT_TRUE(Elm327::parse_reply("410D32\r", 0x01, 0x0C, d) == ElmResult::NoData);
    TEST_ASSERT_TRUE(Elm327::parse_reply("62200BFED4\r", 0x22, 0x200A, d) == ElmResult::NoData);
    TEST_ASSERT_TRUE(Elm327::parse_reply("NO DATA\r", 0x01, 0x0C, d) == ElmResult::NoData);
    TEST_ASSERT_TRUE(Elm327::parse_reply("CAN ERROR\r", 0x01, 0x0C, d) == ElmResult::Error);
    TEST_ASSERT_TRUE(Elm327::parse_reply("?\r", 0x01, 0x0C, d) == ElmResult::Error);
    TEST_ASSERT_TRUE(Elm327::parse_reply("", 0x01, 0x0C, d) == ElmResult::NoData);
    TEST_ASSERT_TRUE(Elm327::parse_reply("410C1\r", 0x01, 0x0C, d) == ElmResult::NoData); // cut off
}

static void test_request_text() {
    const VehicleProfile& p = vw_gti_mk7();
    TEST_ASSERT_EQUAL_STRING("010C", Elm327::request_text(p.pids[0]).c_str());
    TEST_ASSERT_EQUAL_STRING("22200A", Elm327::request_text(p.pids[p.pid_count - 4]).c_str());
}

static void test_poller_probe() {
    const VehicleProfile& p = vw_gti_mk7();
    for (bool uds : {true, false}) {
        sim::SimClock clock;
        sim::FakeElm adapter(p, clock, uds);
        sim::DriveSpec spec;
        sim::Car car(spec);
        adapter.attach(&car);
        Elm327 elm(adapter, clock);
        TEST_ASSERT_TRUE(elm.init(p));
        Poller poller(elm, p);
        TEST_ASSERT_EQUAL(uds ? p.pid_count : p.pid_count - 4, poller.probe());
        TEST_ASSERT_EQUAL(uds, poller.has_direct_knock());
        Sample s;
        TEST_ASSERT_TRUE(poller.cycle(s));
        TEST_ASSERT_TRUE(s.has(Sig::Rpm));
        TEST_ASSERT_EQUAL(uds, s.has(Sig::KnockRetard));
    }
}

static void test_elm_timeout_when_adapter_silent() {
    struct Dead : Transport {
        bool write(const char*, size_t) override { return true; }
        int read(char*, size_t) override { return 0; }
    } dead;
    sim::SimClock clock;
    Elm327 elm(dead, clock);
    TEST_ASSERT_FALSE(elm.init(vw_gti_mk7()));
}

// ------------------------------------------------------------ baseline

static void test_stat() {
    Stat s;
    for (float x : {2.f, 4.f, 4.f, 4.f, 5.f, 5.f, 7.f, 9.f}) s.add(x);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 5.0f, s.mean);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.0f, s.sd());
    // Past the cap it keeps adapting instead of freezing.
    Stat capped;
    for (int i = 0; i < 200; i++) capped.add(10.0f, 50);
    for (int i = 0; i < 400; i++) capped.add(20.0f, 50);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 20.0f, capped.mean);
}

static void test_bins() {
    TEST_ASSERT_EQUAL(0, Baseline::rpm_bin(780));
    TEST_ASSERT_EQUAL(1, Baseline::rpm_bin(1000));
    TEST_ASSERT_EQUAL(kRpmBins - 1, Baseline::rpm_bin(6800));
    TEST_ASSERT_EQUAL(0, Baseline::load_bin(5));
    TEST_ASSERT_EQUAL(kLoadBins - 1, Baseline::load_bin(100));
}

static void test_baseline_round_trip_and_corruption() {
    Baseline a;
    sim::learn_baseline(a, vw_gti_mk7(), true, 2);
    std::vector<uint8_t> blob(Baseline::kBlobSize + 64);
    const size_t n = a.serialize(blob.data(), blob.size());
    TEST_ASSERT_TRUE(n > 0);
    TEST_ASSERT_TRUE(n <= Baseline::kBlobSize);
    Baseline b;
    TEST_ASSERT_TRUE(b.deserialize(blob.data(), n));
    TEST_ASSERT_EQUAL(a.total_samples, b.total_samples);
    TEST_ASSERT_EQUAL_FLOAT(a.cell(3, 1, CellSig::Timing).mean, b.cell(3, 1, CellSig::Timing).mean);
    TEST_ASSERT_EQUAL_FLOAT(a.pedal_max, b.pedal_max);

    blob[40] ^= 0x01; // one flipped bit must be caught
    Baseline c;
    TEST_ASSERT_FALSE(c.deserialize(blob.data(), n));
    TEST_ASSERT_FALSE(c.deserialize(blob.data(), 10));
    TEST_ASSERT_EQUAL(0, a.serialize(blob.data(), 8));
}

// ------------------------------------------------------------ scenarios

static Baseline g_learned[2];
static size_t g_learning_alerts[2];

static void test_learning_raises_no_alerts() {
    for (int uds = 0; uds < 2; uds++) {
        g_learning_alerts[uds] = sim::learn_baseline(g_learned[uds], vw_gti_mk7(), uds);
        TEST_ASSERT_EQUAL(0, g_learning_alerts[uds]);
        TEST_ASSERT_TRUE(g_learned[uds].mature_cells(40) >= 12);
    }
}

static void test_scenarios() {
    for (int uds = 0; uds < 2; uds++) {
        for (const sim::Scenario& sc : sim::scenarios()) {
            Baseline b = g_learned[uds];
            sim::RunResult r = sim::run_drive(sc.spec, b, vw_gti_mk7(), uds);
            TEST_ASSERT_TRUE_MESSAGE(sc.matches(r.rules()), sc.name);
        }
    }
}

// Forty more healthy drives the baseline never saw, 4 C to 33 C.
static void test_no_false_alerts_on_unseen_healthy_drives() {
    for (int uds = 0; uds < 2; uds++) {
        Baseline b = g_learned[uds];
        for (int i = 0; i < 40; i++) {
            sim::DriveSpec spec;
            spec.seed = 5000 + i;
            spec.ambient_c = 4.0f + (i * 11) % 30;
            spec.cold_start = i % 3 != 0;
            sim::RunResult r = sim::run_drive(spec, b, vw_gti_mk7(), uds);
            TEST_ASSERT_EQUAL_MESSAGE(0, r.alerts.size(), "false alert on a healthy drive");
        }
    }
}

// A fault that persists for many drives must not be absorbed as "normal".
static void test_fault_is_not_learned() {
    Baseline b = g_learned[1];
    sim::Scenario leak = sim::scenarios()[4];
    TEST_ASSERT_EQUAL_STRING("boost_leak", leak.name);
    for (int i = 0; i < 10; i++) {
        leak.spec.seed = 7000 + i;
        sim::RunResult r = sim::run_drive(leak.spec, b, vw_gti_mk7(), true);
        TEST_ASSERT_TRUE_MESSAGE(r.rules().count(RuleId::BoostLow), "leak stopped being reported");
    }
}

static void test_alerts_are_rate_limited() {
    Baseline b = g_learned[1];
    sim::Scenario heat = sim::scenarios()[2];
    sim::RunResult r = sim::run_drive(heat.spec, b, vw_gti_mk7(), true);
    size_t count = 0;
    uint32_t last = 0;
    for (const Alert& a : r.alerts) {
        if (a.rule != RuleId::HeatKnock) continue;
        if (count) TEST_ASSERT_TRUE(a.t_ms - last >= Config().cooldown_ms);
        last = a.t_ms;
        count++;
    }
    TEST_ASSERT_TRUE(count >= 1);
}

static void test_nothing_fires_before_learning() {
    // Day one, empty baseline, healthy car: the absolute rules must stay quiet.
    Baseline empty;
    sim::DriveSpec spec;
    spec.seed = 42;
    TEST_ASSERT_EQUAL(0, sim::run_drive(spec, empty, vw_gti_mk7(), true).alerts.size());
}

static void test_direct_knock_works_on_day_one() {
    Baseline empty;
    sim::DriveSpec spec;
    spec.seed = 43;
    spec.faults.bad_fuel = true;
    TEST_ASSERT_TRUE(sim::run_drive(spec, empty, vw_gti_mk7(), true).rules().count(RuleId::Knock));
}

// ------------------------------------------------------------ model request / reply

static Alert sample_alert() {
    Baseline b = g_learned[1];
    return sim::run_drive(sim::scenarios()[2].spec, b, vw_gti_mk7(), true).alerts.at(0);
}

static void test_anthropic_request_shape() {
    LlmConfig cfg;
    JsonDocument doc;
    TEST_ASSERT_FALSE(deserializeJson(doc, build_request(cfg, vw_gti_mk7(), sample_alert(), 0.8f)));
    TEST_ASSERT_EQUAL_STRING("claude-opus-5-6", doc["model"]);
    TEST_ASSERT_TRUE(doc["max_tokens"].as<int>() > 0);
    TEST_ASSERT_TRUE(doc["system"].is<const char*>());
    TEST_ASSERT_EQUAL_STRING("user", doc["messages"][0]["role"]);
    TEST_ASSERT_EQUAL_STRING("json_schema", doc["output_config"]["format"]["type"]);
    TEST_ASSERT_FALSE(doc["output_config"]["format"]["schema"]["additionalProperties"].as<bool>());
    TEST_ASSERT_EQUAL(5, doc["output_config"]["format"]["schema"]["required"].size());
    TEST_ASSERT_EQUAL_STRING("default", doc["fallbacks"]);
    // The user message is itself JSON carrying the alert and its evidence.
    JsonDocument user;
    TEST_ASSERT_FALSE(deserializeJson(user, doc["messages"][0]["content"].as<const char*>()));
    TEST_ASSERT_EQUAL_STRING("heat_knock", user["alert"]["rule"]);
    TEST_ASSERT_TRUE(user["alert"]["evidence"].size() >= 3);
    // Sampling parameters and a thinking budget are rejected by this model.
    TEST_ASSERT_TRUE(doc["temperature"].isNull());
    TEST_ASSERT_TRUE(doc["thinking"].isNull());
}

static void test_openai_compatible_request_shape() {
    LlmConfig cfg;
    cfg.provider = Provider::OpenAICompatible;
    cfg.model = "muse-spark-1.3";
    JsonDocument doc;
    TEST_ASSERT_FALSE(deserializeJson(doc, build_request(cfg, vw_gti_mk7(), sample_alert(), 0.8f)));
    TEST_ASSERT_EQUAL_STRING("system", doc["messages"][0]["role"]);
    TEST_ASSERT_EQUAL_STRING("user", doc["messages"][1]["role"]);
    TEST_ASSERT_TRUE(doc["output_config"].isNull());
    TEST_ASSERT_TRUE(doc["fallbacks"].isNull());
}

static const char* kGoodJson =
    "{\\\"headline\\\":\\\"Heat-soaked intake, timing pulled\\\",\\\"explanation\\\":\\\"Intake air is 61 C.\\\","
    "\\\"likely_causes\\\":[\\\"Heat soak\\\",\\\"Fuel\\\"],\\\"action\\\":\\\"Ease off.\\\",\\\"urgency\\\":\\\"monitor\\\"}";

static void test_parse_anthropic_reply() {
    LlmConfig cfg;
    Explanation ex;
    std::string err;
    // A thinking block comes first; the JSON is in the last text block.
    std::string body = std::string("{\"type\":\"message\",\"model\":\"claude-opus-5-6\",\"content\":["
                                   "{\"type\":\"thinking\",\"thinking\":\"\",\"signature\":\"x\"},"
                                   "{\"type\":\"text\",\"text\":\"") + kGoodJson +
                       "\"}],\"stop_reason\":\"end_turn\"}";
    TEST_ASSERT_TRUE_MESSAGE(parse_response(cfg, body, ex, err), err.c_str());
    TEST_ASSERT_EQUAL_STRING("Heat-soaked intake, timing pulled", ex.headline.c_str());
    TEST_ASSERT_EQUAL(2, ex.likely_causes.size());
    TEST_ASSERT_EQUAL_STRING("monitor", ex.urgency.c_str());

    // Output that hit a limit, was refused, or failed the schema is discarded.
    for (const char* stop : {"max_tokens", "refusal", "schema_enforcement_failed"}) {
        std::string bad = std::string("{\"content\":[{\"type\":\"text\",\"text\":\"") + kGoodJson +
                          "\"}],\"stop_reason\":\"" + stop + "\"}";
        TEST_ASSERT_FALSE(parse_response(cfg, bad, ex, err));
    }
    TEST_ASSERT_FALSE(parse_response(cfg, "{\"type\":\"error\",\"error\":{\"type\":"
                                          "\"authentication_error\",\"message\":\"invalid x-api-key\"}}", ex, err));
    TEST_ASSERT_EQUAL_STRING("invalid x-api-key", err.c_str());
    TEST_ASSERT_FALSE(parse_response(cfg, "<html>502 Bad Gateway</html>", ex, err));
    TEST_ASSERT_FALSE(parse_response(cfg, "", ex, err));
}

static void test_parse_openai_compatible_reply() {
    LlmConfig cfg;
    cfg.provider = Provider::OpenAICompatible;
    Explanation ex;
    std::string err;
    // Models without enforced JSON often wrap it in prose or a code fence.
    std::string body = std::string("{\"choices\":[{\"message\":{\"role\":\"assistant\",\"content\":"
                                   "\"Here you go:\\n```json\\n") + kGoodJson + "\\n```\"}}]}";
    TEST_ASSERT_TRUE_MESSAGE(parse_response(cfg, body, ex, err), err.c_str());
    TEST_ASSERT_EQUAL_STRING("Ease off.", ex.action.c_str());
    TEST_ASSERT_FALSE(parse_response(cfg, "{\"choices\":[{\"message\":{\"content\":\"Sorry, no.\"}}]}", ex, err));
    TEST_ASSERT_FALSE(parse_response(cfg, "{\"choices\":[]}", ex, err));
}

static void test_alert_json() {
    Explanation ex;
    ex.headline = "Quote \" and newline \n survive";
    JsonDocument doc;
    TEST_ASSERT_FALSE(deserializeJson(doc, alert_json(sample_alert(), &ex)));
    TEST_ASSERT_EQUAL_STRING("warning", doc["severity"]);
    TEST_ASSERT_EQUAL_STRING(ex.headline.c_str(), doc["ai"]["headline"]);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_decode_known_values);
    RUN_TEST(test_encode_decode_round_trip);
    RUN_TEST(test_parse_reply);
    RUN_TEST(test_request_text);
    RUN_TEST(test_poller_probe);
    RUN_TEST(test_elm_timeout_when_adapter_silent);
    RUN_TEST(test_stat);
    RUN_TEST(test_bins);
    RUN_TEST(test_baseline_round_trip_and_corruption);
    RUN_TEST(test_learning_raises_no_alerts);
    RUN_TEST(test_scenarios);
    RUN_TEST(test_no_false_alerts_on_unseen_healthy_drives);
    RUN_TEST(test_fault_is_not_learned);
    RUN_TEST(test_alerts_are_rate_limited);
    RUN_TEST(test_nothing_fires_before_learning);
    RUN_TEST(test_direct_knock_works_on_day_one);
    RUN_TEST(test_anthropic_request_shape);
    RUN_TEST(test_openai_compatible_request_shape);
    RUN_TEST(test_parse_anthropic_reply);
    RUN_TEST(test_parse_openai_compatible_reply);
    RUN_TEST(test_alert_json);
    return UNITY_END();
}
