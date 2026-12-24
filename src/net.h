// WiFi, HTTPS, phone push notifications and the model call.
#pragma once
#include <Arduino.h>

#include "sentinel/explain.h"

namespace net {

void begin();          // start WiFi (non-blocking) and time sync
bool online();         // WiFi up and clock set (needed to verify certificates)
String ip();

// Push a notification to the driver's phone through ntfy. priority 1..5.
bool push(const String& title, const String& body, int priority, const char* tags);

// Ask the configured model to explain an alert. Blocks for several seconds.
bool explain(const sentinel::VehicleProfile& vehicle, const sentinel::Alert& alert,
             float maturity, sentinel::Explanation& out, std::string& error);

bool llm_configured();

} // namespace net
