#include "sentinel/baseline.h"

#include <cstring>

namespace sentinel {

void Stat::add(float x, uint16_t cap) {
    if (n < cap) n++;
    const float alpha = 1.0f / n;
    const float delta = x - mean;
    mean += alpha * delta;
    var = (1.0f - alpha) * (var + alpha * delta * delta);
}

Sig to_sig(CellSig c) {
    switch (c) {
    case CellSig::Timing: return Sig::Timing;
    case CellSig::Map: return Sig::Map;
    case CellSig::Maf: return Sig::Maf;
    case CellSig::Stft: return Sig::Stft;
    default: return Sig::KnockRetard;
    }
}

float sd_floor(CellSig c) {
    switch (c) {
    case CellSig::Timing: return 1.0f; // degrees
    case CellSig::Map: return 3.0f;    // kPa
    case CellSig::Maf: return 1.5f;    // g/s
    case CellSig::Stft: return 2.0f;   // %
    default: return 0.5f;              // degrees of knock retard
    }
}

int Baseline::rpm_bin(float rpm) {
    static const float edges[kRpmBins - 1] = {1000, 1500, 2000, 2500, 3000, 4000, 5000};
    int b = 0;
    while (b < kRpmBins - 1 && rpm >= edges[b]) b++;
    return b;
}

int Baseline::load_bin(float load) {
    static const float edges[kLoadBins - 1] = {20, 35, 50, 65, 80};
    int b = 0;
    while (b < kLoadBins - 1 && load >= edges[b]) b++;
    return b;
}

int Baseline::mature_cells(uint16_t min_n) const {
    int count = 0;
    for (int r = 0; r < kRpmBins; r++)
        for (int l = 0; l < kLoadBins; l++)
            if (ready(r, l, min_n)) count++;
    return count;
}

void Baseline::visit(int rb, int lb) {
    CellMeta& m = meta[rb][lb];
    const uint16_t drive = static_cast<uint16_t>(drives);
    if (m.last_drive != drive) {
        m.last_drive = drive;
        if (m.drives < 255) m.drives++;
    }
}

uint32_t crc32(const uint8_t* data, size_t n) {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; i++) {
        crc ^= data[i];
        for (int k = 0; k < 8; k++) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return ~crc;
}

namespace {
constexpr uint32_t kMagic = 0x3142534Fu; // "OSB1"
constexpr uint32_t kVersion = 1;
struct Header {
    uint32_t magic, version, length, crc;
};
constexpr size_t kPayload = sizeof(Baseline::cells) + sizeof(Baseline::meta) + sizeof(Baseline::wot_map) +
                            sizeof(Baseline::scalars) + sizeof(float) + 2 * sizeof(uint32_t);
} // namespace

size_t Baseline::serialize(uint8_t* out, size_t cap) const {
    if (cap < sizeof(Header) + kPayload) return 0;
    uint8_t* p = out + sizeof(Header);
    auto put = [&](const void* src, size_t n) {
        std::memcpy(p, src, n);
        p += n;
    };
    put(cells, sizeof(cells));
    put(meta, sizeof(meta));
    put(wot_map, sizeof(wot_map));
    put(scalars, sizeof(scalars));
    put(&pedal_max, sizeof(pedal_max));
    put(&total_samples, sizeof(total_samples));
    put(&drives, sizeof(drives));
    Header h{kMagic, kVersion, static_cast<uint32_t>(kPayload),
             crc32(out + sizeof(Header), kPayload)};
    std::memcpy(out, &h, sizeof(h));
    return sizeof(Header) + kPayload;
}

bool Baseline::deserialize(const uint8_t* in, size_t n) {
    Header h;
    if (n < sizeof(h) + kPayload) return false;
    std::memcpy(&h, in, sizeof(h));
    if (h.magic != kMagic || h.version != kVersion || h.length != kPayload) return false;
    const uint8_t* p = in + sizeof(h);
    if (crc32(p, kPayload) != h.crc) return false;
    auto get = [&](void* dst, size_t len) {
        std::memcpy(dst, p, len);
        p += len;
    };
    get(cells, sizeof(cells));
    get(meta, sizeof(meta));
    get(wot_map, sizeof(wot_map));
    get(scalars, sizeof(scalars));
    get(&pedal_max, sizeof(pedal_max));
    get(&total_samples, sizeof(total_samples));
    get(&drives, sizeof(drives));
    return true;
}

} // namespace sentinel
