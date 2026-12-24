#include "ble_link.h"

#include <algorithm>

namespace {
// Bytes from the adapter arrive on the Bluetooth task and are consumed on
// the main task.
portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
char g_buf[1024];
volatile size_t g_head = 0, g_tail = 0;

bool contains_ci(const std::string& haystack, const char* needle) {
    std::string h = haystack, n = needle;
    std::transform(h.begin(), h.end(), h.begin(), ::toupper);
    std::transform(n.begin(), n.end(), n.begin(), ::toupper);
    return h.find(n) != std::string::npos;
}
} // namespace

void BleLink::on_notify(NimBLERemoteCharacteristic*, uint8_t* data, size_t len, bool) {
    portENTER_CRITICAL(&g_mux);
    for (size_t i = 0; i < len; i++) {
        const size_t next = (g_head + 1) % sizeof(g_buf);
        if (next == g_tail) break; // full: drop rather than overwrite
        g_buf[g_head] = static_cast<char>(data[i]);
        g_head = next;
    }
    portEXIT_CRITICAL(&g_mux);
}

void BleLink::begin() {
    NimBLEDevice::init("obd-sentinel");
    NimBLEDevice::setPower(ESP_PWR_LVL_P9);
}

bool BleLink::connect(const std::vector<const char*>& hints) {
    disconnect();
    NimBLEScan* scan = NimBLEDevice::getScan();
    scan->setActiveScan(true);
    scan->setInterval(100);
    scan->setWindow(80);
    NimBLEScanResults found = scan->start(5, false);

    NimBLEAddress target("");
    bool have_target = false;
    for (int i = 0; i < found.getCount(); i++) {
        NimBLEAdvertisedDevice dev = found.getDevice(i);
        const std::string name = dev.getName();
        Serial.printf("[ble] saw %s  \"%s\"  rssi %d\n", dev.getAddress().toString().c_str(),
                      name.c_str(), dev.getRSSI());
        if (have_target || name.empty()) continue;
        for (const char* hint : hints) {
            if (contains_ci(name, hint)) {
                target = dev.getAddress();
                name_ = name;
                have_target = true;
                break;
            }
        }
    }
    scan->clearResults();
    if (!have_target) return false;

    Serial.printf("[ble] connecting to \"%s\"\n", name_.c_str());
    client_ = NimBLEDevice::createClient();
    client_->setConnectTimeout(8);
    if (!client_->connect(target)) {
        Serial.println("[ble] connect failed");
        disconnect();
        return false;
    }
    if (!find_serial_service()) {
        Serial.println("[ble] no serial-style service on this device");
        disconnect();
        return false;
    }
    g_head = g_tail = 0;
    return true;
}

bool BleLink::find_serial_service() {
    std::vector<NimBLERemoteService*>* services = client_->getServices(true);
    if (!services) return false;
    for (NimBLERemoteService* svc : *services) {
        const std::string uuid = svc->getUUID().toString();
        // Skip the generic services every BLE device has.
        if (uuid == "0x1800" || uuid == "0x1801" || uuid == "0x180a") continue;

        NimBLERemoteCharacteristic* notify = nullptr;
        NimBLERemoteCharacteristic* writable = nullptr;
        std::vector<NimBLERemoteCharacteristic*>* chars = svc->getCharacteristics(true);
        if (!chars) continue;
        for (NimBLERemoteCharacteristic* c : *chars)
            if (!notify && (c->canNotify() || c->canIndicate())) notify = c;
        // Prefer a write characteristic that is separate from the notify one.
        for (NimBLERemoteCharacteristic* c : *chars)
            if ((c->canWrite() || c->canWriteNoResponse()) && (!writable || writable == notify))
                writable = c;
        if (!notify || !writable) continue;

        if (!notify->subscribe(notify->canNotify(), on_notify)) continue;
        rx_ = notify;
        tx_ = writable;
        tx_with_response_ = !writable->canWriteNoResponse();
        Serial.printf("[ble] service %s  write %s  notify %s\n", uuid.c_str(),
                      tx_->getUUID().toString().c_str(), rx_->getUUID().toString().c_str());
        return true;
    }
    return false;
}

void BleLink::disconnect() {
    if (client_) {
        if (client_->isConnected()) client_->disconnect();
        NimBLEDevice::deleteClient(client_);
    }
    client_ = nullptr;
    tx_ = rx_ = nullptr;
}

bool BleLink::write(const char* data, size_t n) {
    if (!connected()) return false;
    // Stay within the smallest BLE packet (20 bytes) so every adapter copes.
    for (size_t off = 0; off < n; off += 20) {
        const size_t len = std::min<size_t>(20, n - off);
        if (!tx_->writeValue(reinterpret_cast<const uint8_t*>(data + off), len, tx_with_response_))
            return false;
    }
    return true;
}

int BleLink::read(char* buf, size_t n) {
    int count = 0;
    portENTER_CRITICAL(&g_mux);
    while (static_cast<size_t>(count) < n && g_tail != g_head) {
        buf[count++] = g_buf[g_tail];
        g_tail = (g_tail + 1) % sizeof(g_buf);
    }
    portEXIT_CRITICAL(&g_mux);
    return count;
}
