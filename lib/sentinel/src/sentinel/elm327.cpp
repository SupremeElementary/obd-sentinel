#include "sentinel/elm327.h"

#include <algorithm>
#include <cstdio>

namespace sentinel {

static int hex_nibble(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

ElmResult Elm327::command(const std::string& cmd, std::string& reply, uint32_t timeout_ms) {
    char buf[64];
    while (io_.read(buf, sizeof(buf)) > 0) {} // drop anything stale
    std::string line = cmd + "\r";
    if (!io_.write(line.data(), line.size())) return ElmResult::Error;

    reply.clear();
    const uint32_t start = clock_.millis();
    while (clock_.millis() - start < timeout_ms) {
        int n = io_.read(buf, sizeof(buf));
        if (n <= 0) {
            clock_.sleep_ms(2);
            continue;
        }
        for (int i = 0; i < n; i++) {
            if (buf[i] == '>') return ElmResult::Ok;
            if (buf[i] != '\0') reply.push_back(buf[i]);
        }
        if (reply.size() > 512) return ElmResult::Error;
    }
    return ElmResult::Timeout;
}

bool Elm327::init(const VehicleProfile& p) {
    std::string r;
    // ATZ reboots the adapter and can take a second or more.
    if (command("ATZ", r, 4000) != ElmResult::Ok) return false;
    auto at = r.find("ELM327");
    version_ = at == std::string::npos ? "unknown" : r.substr(at);
    version_.erase(std::remove_if(version_.begin(), version_.end(),
                                  [](char c) { return c == '\r' || c == '\n'; }),
                   version_.end());

    const std::string setup[] = {
        "ATE0",  // echo off
        "ATL0",  // no line feeds
        "ATS0",  // no spaces in replies
        "ATH0",  // no CAN headers in replies
        "ATAT1", // adaptive timing
        "ATSP6", // ISO 15765-4 CAN, 11-bit ids, 500 kbit/s
        std::string("ATSH") + p.tx_header,  // talk to the engine computer only
        std::string("ATCRA") + p.rx_filter, // and listen to it only
    };
    for (const auto& cmd : setup) {
        if (command(cmd, r) != ElmResult::Ok) return false;
        if (r.find('?') != std::string::npos) return false; // adapter rejected it
    }
    return true;
}

std::string Elm327::request_text(const PidDef& pid) {
    char req[16];
    if (pid.service == 0x22)
        std::snprintf(req, sizeof(req), "22%04X", pid.id);
    else
        std::snprintf(req, sizeof(req), "%02X%02X", pid.service, pid.id & 0xFF);
    return req;
}

ElmResult Elm327::parse_reply(const std::string& reply, uint8_t service, uint16_t id,
                              std::vector<uint8_t>& data) {
    data.clear();
    if (reply.find("NO DATA") != std::string::npos) return ElmResult::NoData;
    if (reply.find("UNABLE") != std::string::npos || reply.find("ERROR") != std::string::npos ||
        reply.find("STOPPED") != std::string::npos || reply.find('?') != std::string::npos)
        return ElmResult::Error;

    // Walk the reply line by line; each data line is a run of hex digits.
    size_t pos = 0;
    while (pos <= reply.size()) {
        size_t end = reply.find_first_of("\r\n", pos);
        if (end == std::string::npos) end = reply.size();
        std::vector<uint8_t> bytes;
        bool hex_line = end > pos;
        int hi = -1;
        for (size_t i = pos; i < end && hex_line; i++) {
            char c = reply[i];
            if (c == ' ') continue;
            int nib = hex_nibble(c);
            if (nib < 0) {
                hex_line = false;
            } else if (hi < 0) {
                hi = nib;
            } else {
                bytes.push_back(static_cast<uint8_t>((hi << 4) | nib));
                hi = -1;
            }
        }
        if (hex_line && !bytes.empty()) {
            if (bytes.size() >= 3 && bytes[0] == 0x7F && bytes[1] == service)
                return ElmResult::Negative;
            const size_t head = service == 0x22 ? 3 : 2;
            bool match = bytes.size() > head && bytes[0] == service + 0x40;
            if (match && service == 0x22)
                match = bytes[1] == (id >> 8) && bytes[2] == (id & 0xFF);
            else if (match)
                match = bytes[1] == (id & 0xFF);
            if (match) {
                data.assign(bytes.begin() + head, bytes.end());
                return ElmResult::Ok;
            }
        }
        pos = end + 1;
    }
    return ElmResult::NoData;
}

ElmResult Elm327::query(const PidDef& pid, float& value) {
    std::string reply;
    ElmResult r = command(request_text(pid), reply, 1000);
    if (r != ElmResult::Ok) return r;
    std::vector<uint8_t> data;
    r = parse_reply(reply, pid.service, pid.id, data);
    if (r != ElmResult::Ok) return r;
    return decode_value(pid.decode, data.data(), data.size(), value) ? ElmResult::Ok
                                                                      : ElmResult::Error;
}

// ---------------------------------------------------------------- Poller

Poller::Poller(Elm327& elm, const VehicleProfile& profile)
    : elm_(elm), profile_(profile), state_(profile.pid_count) {}

size_t Poller::probe() {
    size_t ok = 0;
    for (size_t i = 0; i < profile_.pid_count; i++) {
        float v;
        // Two tries: the first request after connecting is often slow or lost.
        state_[i].supported = elm_.query(profile_.pids[i], v) == ElmResult::Ok ||
                              elm_.query(profile_.pids[i], v) == ElmResult::Ok;
        state_[i].failures = 0;
        ok += state_[i].supported;
    }
    return ok;
}

bool Poller::has_direct_knock() const {
    for (size_t i = 0; i < profile_.pid_count; i++)
        if (profile_.pids[i].sig == Sig::KnockRetard && state_[i].supported) return true;
    return false;
}

bool Poller::cycle(Sample& out) {
    cycle_no_++;
    bool rpm_ok = false;
    bool knock_seen = false;
    float knock_max = 0;

    for (size_t i = 0; i < profile_.pid_count; i++) {
        const PidDef& pid = profile_.pids[i];
        PidState& st = state_[i];
        if (!st.supported || cycle_no_ % pid.every != 0) continue;

        float v;
        ElmResult r = elm_.query(pid, v);
        if (r != ElmResult::Ok) {
            // A PID that keeps failing is dropped until the next probe.
            if (++st.failures >= 5 && pid.sig != Sig::Rpm) st.supported = false;
            continue;
        }
        st.failures = 0;
        if (pid.sig == Sig::KnockRetard) {
            knock_seen = true;
            knock_max = std::max(knock_max, v);
            continue;
        }
        if (pid.sig == Sig::Rpm) rpm_ok = true;
        held_.set(pid.sig, v);
        held_cycle_[static_cast<size_t>(pid.sig)] = cycle_no_;
    }
    if (knock_seen) {
        held_.set(Sig::KnockRetard, knock_max);
        held_cycle_[static_cast<size_t>(Sig::KnockRetard)] = cycle_no_;
    }

    // Slow PIDs keep their last value between polls, but not forever.
    for (size_t s = 0; s < kSigCount; s++)
        if (cycle_no_ - held_cycle_[s] > 25) held_.valid &= ~(1u << s);

    out = held_;
    return rpm_ok;
}

} // namespace sentinel
