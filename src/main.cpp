// OBD Sentinel firmware for ESP32-S3.
//
// Three things run side by side:
//   monitor task  talks to the OBD2 adapter, learns, detects      (this file)
//   notify task   explains alerts with a language model and pushes
//                 them to the driver's phone; needs internet       (this file)
//   main loop     serves the dashboard web page                    (this file)
//
// All the logic that decides whether something is wrong lives in
// lib/sentinel and is the same code the desktop simulator and tests run.
#include <Arduino.h>
#include <ArduinoJson.h>
#include <ESPmDNS.h>
#include <LittleFS.h>
#include <WebServer.h>
#include <WiFi.h>

#include <deque>

#include "ble_link.h"
#include "net.h"
#include "sentinel/detector.h"
#include "sentinel/elm327.h"
#include "settings.h"
#include "web_page.h"

using namespace sentinel;

namespace {

const char* kBaselinePath = "/baseline.bin";
const size_t kMaxAlerts = 20;

struct StoredAlert {
    uint32_t id;
    Alert alert;
    time_t wall = 0;      // clock time, 0 if the clock was not set yet
    bool explained = false;
    Explanation ai;
};

enum class Link { Searching, Connecting, WaitingForEngine, Monitoring };
const char* link_text(Link l) {
    switch (l) {
    case Link::Searching: return "searching for adapter";
    case Link::Connecting: return "setting up adapter";
    case Link::WaitingForEngine: return "waiting for engine";
    default: return "monitoring";
    }
}

// Everything below is shared between tasks and guarded by g_lock.
SemaphoreHandle_t g_lock;
Baseline g_baseline;
Detector g_detector(g_baseline);
std::deque<StoredAlert> g_alerts;
Sample g_live;
Link g_link = Link::Searching;
String g_adapter;
bool g_direct_knock = false;
uint32_t g_next_id = 1;
bool g_reset_requested = false;
volatile uint32_t g_alert_light_until = 0; // status light shows red until then

QueueHandle_t g_notify_queue; // alert ids waiting to be explained and pushed
WebServer g_server(80);
const VehicleProfile& g_vehicle = VEHICLE_PROFILE;

struct Guard {
    Guard() { xSemaphoreTake(g_lock, portMAX_DELAY); }
    ~Guard() { xSemaphoreGive(g_lock); }
};

// ------------------------------------------------------------- status light

void led(uint8_t r, uint8_t g, uint8_t b) {
#if STATUS_LED_PIN >= 0
    neopixelWrite(STATUS_LED_PIN, r, g, b);
#endif
}

void show_link(Link l) {
    {
        Guard guard;
        g_link = l;
    }
    switch (l) {
    case Link::Searching: led(0, 0, 24); break;         // blue
    case Link::Connecting: led(12, 0, 24); break;       // purple
    case Link::WaitingForEngine: led(16, 10, 0); break; // amber
    default: led(0, 16, 0); break;                      // green
    }
}

// ------------------------------------------------------------- baseline storage

void load_baseline() {
    File f = LittleFS.open(kBaselinePath, "r");
    if (!f) {
        Serial.println("[baseline] none stored; starting to learn from scratch");
        return;
    }
    std::vector<uint8_t> blob(f.size());
    f.read(blob.data(), blob.size());
    f.close();
    Guard guard;
    if (g_baseline.deserialize(blob.data(), blob.size()))
        Serial.printf("[baseline] loaded: %u samples over %u drives\n", g_baseline.total_samples,
                      g_baseline.drives);
    else
        Serial.println("[baseline] stored file is damaged or from another version; ignoring it");
}

void save_baseline() {
    std::vector<uint8_t> blob(Baseline::kBlobSize);
    size_t n;
    {
        Guard guard;
        n = g_baseline.serialize(blob.data(), blob.size());
    }
    if (!n) return;
    // Write to a temporary file first so a power cut mid-write (engine off)
    // cannot destroy the existing baseline.
    File f = LittleFS.open("/baseline.tmp", "w");
    if (!f) return;
    const bool ok = f.write(blob.data(), n) == n;
    f.close();
    if (ok) {
        LittleFS.remove(kBaselinePath);
        LittleFS.rename("/baseline.tmp", kBaselinePath);
    }
}

// ------------------------------------------------------------- monitor task

void record_alert(const Alert& a) {
    uint32_t id;
    {
        Guard guard;
        StoredAlert s;
        s.id = id = g_next_id++;
        s.alert = a;
        const time_t now = time(nullptr);
        s.wall = now > 1700000000 ? now : 0;
        g_alerts.push_front(s);
        if (g_alerts.size() > kMaxAlerts) g_alerts.pop_back();
    }
    Serial.printf("[alert] %s: %s\n", to_string(a.severity), a.title);
    g_alert_light_until = millis() + 60000;
    xQueueSend(g_notify_queue, &id, 0);
#if BUZZER_PIN >= 0
    if (a.severity == Severity::Critical) {
        digitalWrite(BUZZER_PIN, HIGH);
        delay(400);
        digitalWrite(BUZZER_PIN, LOW);
    }
#endif
}

void monitor_task(void*) {
    static BleLink ble;
    static ArduinoClock clock;
    ble.begin();
    const std::vector<const char*> hints = ADAPTER_NAME_HINTS;

    for (;;) {
        show_link(Link::Searching);
        if (!ble.connect(hints)) {
            delay(5000);
            continue;
        }
        show_link(Link::Connecting);
        Elm327 elm(ble, clock);
        if (!elm.init(g_vehicle)) {
            Serial.println("[elm] adapter did not accept setup commands");
            delay(3000);
            continue;
        }
        Serial.printf("[elm] adapter: %s\n", elm.adapter_version().c_str());
        {
            Guard guard;
            g_adapter = String(ble.device_name().c_str()) + " / " + elm.adapter_version().c_str();
        }
        Poller poller(elm, g_vehicle);

        // Stay with this adapter until the Bluetooth link drops.
        while (ble.connected()) {
            show_link(Link::WaitingForEngine);
            const size_t supported = poller.probe();
            if (supported == 0) { // ignition off: the engine computer is asleep
                delay(4000);
                continue;
            }
            Serial.printf("[obd] car answers %u of %u requests; knock: %s\n", (unsigned)supported,
                          (unsigned)g_vehicle.pid_count,
                          poller.has_direct_knock() ? "direct" : "inferred from timing");
            for (size_t i = 0; i < g_vehicle.pid_count; i++)
                if (!poller.supported(i))
                    Serial.printf("[obd]   not available: %s\n",
                                  Elm327::request_text(g_vehicle.pids[i]).c_str());
            {
                Guard guard;
                g_direct_knock = poller.has_direct_knock();
            }
            show_link(Link::Monitoring);

            int misses = 0;
            uint32_t last_save = millis();
            while (ble.connected() && misses < 10) {
                const uint32_t cycle_start = millis();
                Sample s;
                if (!poller.cycle(s)) {
                    misses++;
                    delay(200);
                    continue;
                }
                misses = 0;
                s.t_ms = millis();

                Alert fired[4];
                size_t n;
                {
                    Guard guard;
                    if (g_reset_requested) {
                        g_baseline.reset();
                        g_reset_requested = false;
                    }
                    n = g_detector.update(s, fired, 4);
                    g_live = s;
                }
                for (size_t i = 0; i < n; i++) record_alert(fired[i]);
                if (millis() < g_alert_light_until) led(32, 0, 0); // red for a minute after an alert
                else led(0, 16, 0);

                if (millis() - last_save > 5 * 60 * 1000) {
                    save_baseline();
                    last_save = millis();
                }
                // Aim for two samples a second; most adapters are slower anyway.
                const uint32_t took = millis() - cycle_start;
                if (took < 500) delay(500 - took);
            }
            // Engine stopped or link lost: keep what was learned on this drive.
            save_baseline();
            {
                Guard guard;
                g_live = Sample();
            }
        }
        Serial.println("[ble] link lost");
    }
}

// ------------------------------------------------------------- notify task

void notify_task(void*) {
    for (;;) {
        uint32_t id;
        if (xQueueReceive(g_notify_queue, &id, portMAX_DELAY) != pdTRUE) continue;

        Alert alert;
        float maturity;
        bool found = false;
        {
            Guard guard;
            for (const StoredAlert& s : g_alerts)
                if (s.id == id) {
                    alert = s.alert;
                    found = true;
                }
            maturity = g_detector.maturity();
        }
        if (!found) continue;

        // No signal right now? Hold the alert for up to ten minutes. It is
        // already on the dashboard and the status light either way.
        for (int waited = 0; !net::online() && waited < 600; waited += 5) delay(5000);

        const int priority = alert.severity == Severity::Critical ? 5
                           : alert.severity == Severity::Warning ? 4 : 3;
        const char* tags = alert.severity == Severity::Critical ? "rotating_light" : "warning";

        // Critical alerts go out at once with the built-in text. Waiting
        // several seconds for a model is the wrong trade when it is urgent.
        if (alert.severity == Severity::Critical) net::push(alert.title, alert.summary, priority, tags);

        Explanation ai;
        std::string error;
        if (net::explain(g_vehicle, alert, maturity, ai, error)) {
            {
                Guard guard;
                for (StoredAlert& s : g_alerts)
                    if (s.id == id) {
                        s.ai = ai;
                        s.explained = true;
                    }
            }
            String body = ai.explanation.c_str();
            if (!ai.action.empty()) body += String("\n\nDo now: ") + ai.action.c_str();
            net::push(ai.headline.c_str(), body, priority, tags);
        } else {
            Serial.printf("[llm] no explanation (%s); using built-in text\n", error.c_str());
            if (alert.severity != Severity::Critical)
                net::push(alert.title, alert.summary, priority, tags);
        }
    }
}

// ------------------------------------------------------------- web dashboard

void handle_page() {
    g_server.sendHeader("Content-Encoding", "gzip");
    g_server.send_P(200, "text/html", reinterpret_cast<const char*>(WEB_PAGE_GZ), WEB_PAGE_GZ_LEN);
}

void handle_state() {
    JsonDocument doc;
    {
        Guard guard;
        doc["vehicle"] = g_vehicle.name;
        doc["simulated"] = false;
        doc["link"] = link_text(g_link);
        doc["adapter"] = g_adapter;
        doc["knock_source"] = g_direct_knock ? "direct" : "timing";
        doc["maturity"] = g_detector.maturity();
        doc["drives"] = g_baseline.drives;
        doc["samples"] = g_baseline.total_samples;
        doc["online"] = net::online();
        doc["ai"] = net::llm_configured() ? LLM_MODEL : "";
        doc["uptime_s"] = millis() / 1000;

        JsonObject live = doc["live"].to<JsonObject>();
        for (size_t i = 0; i < kSigCount; i++) {
            const Sig sig = static_cast<Sig>(i);
            if (g_live.has(sig)) live[info(sig).key] = roundf(g_live.get(sig) * 10) / 10;
        }
        const Derived& d = g_detector.derived();
        JsonObject ctx = doc["context"].to<JsonObject>();
        ctx["cell_ready"] = d.cell_ready;
        ctx["rpm_bin"] = d.rpm_bin;
        ctx["load_bin"] = d.load_bin;
        ctx["timing_normal"] = roundf(d.normal[static_cast<size_t>(CellSig::Timing)] * 10) / 10;
        ctx["map_normal"] = roundf(d.normal[static_cast<size_t>(CellSig::Map)] * 10) / 10;
        ctx["knock"] = roundf(d.knock * 10) / 10;

        JsonArray alerts = doc["alerts"].to<JsonArray>();
        for (const StoredAlert& s : g_alerts) {
            JsonDocument one;
            deserializeJson(one, alert_json(s.alert, s.explained ? &s.ai : nullptr));
            one["id"] = s.id;
            one["wall"] = static_cast<uint32_t>(s.wall);
            one["age_s"] = (millis() - s.alert.t_ms) / 1000;
            alerts.add(one);
        }

        JsonArray cells = doc["cells"].to<JsonArray>();
        for (int r = 0; r < kRpmBins; r++)
            for (int l = 0; l < kLoadBins; l++) {
                const Stat& t = g_baseline.cell(r, l, CellSig::Timing);
                if (!t.n) continue;
                JsonArray c = cells.add<JsonArray>();
                c.add(r);
                c.add(l);
                c.add(t.n);
                c.add(g_baseline.ready(r, l, g_detector.config().min_cell_samples));
                c.add(roundf(t.mean * 10) / 10);
            }
    }
    String out;
    serializeJson(doc, out);
    g_server.send(200, "application/json", out);
}

void handle_reset() {
    {
        Guard guard;
        g_reset_requested = true; // applied by the monitor task between samples
        if (g_link != Link::Monitoring) {
            g_baseline.reset();
            g_reset_requested = false;
        }
    }
    LittleFS.remove(kBaselinePath);
    g_server.send(200, "application/json", "{\"ok\":true}");
}

} // namespace

void setup() {
    Serial.begin(115200);
    delay(300);
    Serial.printf("\nOBD Sentinel  |  %s\n", g_vehicle.name);
#if BUZZER_PIN >= 0
    pinMode(BUZZER_PIN, OUTPUT);
#endif
    g_lock = xSemaphoreCreateMutex();
    g_notify_queue = xQueueCreate(8, sizeof(uint32_t));

    if (!LittleFS.begin(true)) Serial.println("[fs] could not mount storage; learning will not persist");
    load_baseline();

    net::begin();
    g_server.on("/", handle_page);
    g_server.on("/api/state", handle_state);
    g_server.on("/api/reset-baseline", HTTP_POST, handle_reset);
    g_server.begin();

    xTaskCreatePinnedToCore(monitor_task, "monitor", 12288, nullptr, 2, nullptr, 1);
    xTaskCreatePinnedToCore(notify_task, "notify", 16384, nullptr, 1, nullptr, 1);
}

void loop() {
    static bool announced = false;
    if (!announced && WiFi.status() == WL_CONNECTED) {
        announced = true;
        MDNS.begin("obd-sentinel");
        Serial.printf("[wifi] connected. Dashboard: http://%s/  or  http://obd-sentinel.local/\n",
                      net::ip().c_str());
    }
    g_server.handleClient();
    delay(5);
}
