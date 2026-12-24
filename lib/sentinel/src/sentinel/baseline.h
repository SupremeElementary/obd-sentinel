// The learned model of "normal" for one specific car.
//
// Engine readings only mean something in context: 10 degrees of timing is
// normal at full load and alarming at light cruise. So the baseline is a grid
// of operating points (engine speed x engine load). Each cell keeps a running
// mean and variance of the signals that depend on the operating point. A few
// car-wide values (warm coolant temperature, long-term fuel trim, ...) are
// tracked alongside.
//
// The whole thing is a few kilobytes of plain data, so it fits in flash and
// is cheap to update on every sample.
#pragma once
#include "sentinel/signals.h"

namespace sentinel {

// Running mean/variance. After `cap` samples it becomes an exponential
// average, so the baseline keeps tracking slow, legitimate change (seasons,
// ageing) without being dragged around by a single drive.
struct Stat {
    float mean = 0;
    float var = 0;
    uint16_t n = 0;

    void add(float x, uint16_t cap = 2000);
    float sd() const { return std::sqrt(var); }
};

enum class CellSig : uint8_t { Timing, Map, Maf, Stft, Knock, Count };
constexpr size_t kCellSigCount = static_cast<size_t>(CellSig::Count);

Sig to_sig(CellSig c);
// Smallest spread we will believe. Stops a very quiet signal (knock retard
// that has always read 0.0) from turning sensor noise into a huge z-score.
float sd_floor(CellSig c);

constexpr int kRpmBins = 8;
constexpr int kLoadBins = 6;

enum class Scalar : uint8_t {
    CoolantWarm,  // coolant temperature once fully warm, C
    Ltft,         // long-term fuel trim when warm, %
    VoltageRun,   // system voltage with the engine running, V
    IatRiseSlow,  // intake temp above ambient, below 15 km/h
    IatRiseMid,   // ... 15 to 60 km/h
    IatRiseFast,  // ... above 60 km/h
    WarmupSecs,   // seconds from a cold start to 75 C
    Count
};
constexpr size_t kScalarCount = static_cast<size_t>(Scalar::Count);

// A cell is only trusted once it has been visited on several separate
// drives. One long stretch at a single throttle position gives plenty of
// samples but a misleadingly narrow picture of what the cell looks like.
struct CellMeta {
    uint16_t last_drive = 0;
    uint8_t drives = 0;
};

struct Baseline {
    Stat cells[kRpmBins][kLoadBins][kCellSigCount];
    CellMeta meta[kRpmBins][kLoadBins];
    Stat wot_map[kRpmBins]; // manifold pressure at wide-open throttle, by rpm
    Stat scalars[kScalarCount];
    float pedal_max = 0; // highest pedal reading seen; defines "floored" for this car
    uint32_t total_samples = 0;
    uint32_t drives = 0;

    static int rpm_bin(float rpm);
    static int load_bin(float load);

    Stat& cell(int rb, int lb, CellSig c) { return cells[rb][lb][static_cast<size_t>(c)]; }
    const Stat& cell(int rb, int lb, CellSig c) const {
        return cells[rb][lb][static_cast<size_t>(c)];
    }
    Stat& scalar(Scalar s) { return scalars[static_cast<size_t>(s)]; }
    const Stat& scalar(Scalar s) const { return scalars[static_cast<size_t>(s)]; }

    // Enough samples, over enough separate drives, to judge against.
    bool ready(int rb, int lb, uint16_t min_n, uint8_t min_drives = 3) const {
        return cell(rb, lb, CellSig::Timing).n >= min_n && meta[rb][lb].drives >= min_drives;
    }
    void visit(int rb, int lb);
    int mature_cells(uint16_t min_n) const;
    void reset() { *this = Baseline(); }

    // Flash storage: fixed header (magic, version, length, CRC32) + raw data.
    static constexpr size_t kBlobSize =
        16 + sizeof(Stat) * (kRpmBins * kLoadBins * kCellSigCount + kRpmBins + kScalarCount) +
        sizeof(CellMeta) * kRpmBins * kLoadBins + 12;
    size_t serialize(uint8_t* out, size_t cap) const;
    bool deserialize(const uint8_t* in, size_t n);
};

uint32_t crc32(const uint8_t* data, size_t n);

} // namespace sentinel
