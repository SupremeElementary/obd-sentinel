// Copy this file to my_config.h (same folder) and fill it in.
// my_config.h is ignored by git, so your WiFi password and API key stay local.
#pragma once

// ---- WiFi -----------------------------------------------------------------
// In the car this is normally your phone's hotspot. The ESP32 only supports
// 2.4 GHz. On an iPhone turn on "Maximize Compatibility" in Personal Hotspot.
#define WIFI_SSID "your-hotspot-name"
#define WIFI_PASSWORD "your-hotspot-password"

// ---- Which car ------------------------------------------------------------
// vw_gti_mk7()   2017 GTI profile: standard data plus (unverified) VW knock requests
// generic_obd2() any OBD2 car: standard data, knock inferred from timing
#define VEHICLE_PROFILE sentinel::vw_gti_mk7()

// ---- OBD2 adapter (Bluetooth Low Energy) ----------------------------------
// The firmware connects to the first BLE device whose name contains one of
// these words. If yours is not found, open the serial monitor: every device
// seen during the scan is listed there.
#define ADAPTER_NAME_HINTS {"OBD", "VEEPEAK", "Vlink", "ELM"}

// ---- AI explanations (optional) --------------------------------------------
// Leave LLM_API_KEY empty to run without them. Alerts still work; they use
// the built-in descriptions instead.
//
// Provider 1: Claude (default). Create a key at https://platform.claude.com
// claude-opus-5-6 costs roughly 1 to 2 cents per alert. "claude-haiku-5-5" is
// about 100 times cheaper and still good at this.
#define LLM_PROVIDER sentinel::Provider::Anthropic
#define LLM_MODEL "claude-opus-5-6"
#define LLM_API_KEY ""
#define LLM_BASE_URL "https://api.anthropic.com/v1"

// Provider 2: any OpenAI-compatible endpoint, for example Meta Muse.
// Take the base URL from your provider's dashboard; requests go to
// LLM_BASE_URL + "/chat/completions". Not tested against Meta's API.
// #define LLM_PROVIDER sentinel::Provider::OpenAICompatible
// #define LLM_MODEL "muse-spark-1.3"
// #define LLM_BASE_URL "https://<from your Meta developer dashboard>/v1"

// ---- Phone notifications (optional) ---------------------------------------
// Uses ntfy.sh, a free push service. Install the ntfy app, subscribe to a
// topic, and put the same topic here. Anyone who knows the topic name can
// read your alerts, so make it long and random. Empty = no push.
#define NTFY_TOPIC ""
#define NTFY_SERVER "https://ntfy.sh"

// ---- Hardware ---------------------------------------------------------------
// Status light. ESP32-S3-DevKitC-1 has an RGB LED on GPIO 48 (board v1.0) or
// GPIO 38 (v1.1). Set to -1 to disable.
#define STATUS_LED_PIN 48
// Optional active buzzer for critical alerts. -1 = none.
#define BUZZER_PIN -1
