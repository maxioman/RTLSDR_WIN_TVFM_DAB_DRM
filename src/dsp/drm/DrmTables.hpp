#pragma once

#include <complex>
#include <cstdint>
#include <vector>

namespace RTLSDR {
namespace Drm {

enum class Mode : uint8_t {
    A = 0,
    B = 1,
    C = 2,
    D = 3,
    E = 4
};

enum class CellType : uint8_t {
    Unused = 0,
    FreqPilot,
    TimePilot,
    GainPilot,
    AfsPilot,
    Fac,
    Sdc,
    Msc
};

struct ModeParams {
    Mode mode;
    int tu;                  // Useful symbol samples at nominal bbRate
    int tg;                  // Guard interval samples at nominal bbRate
    int ts;                  // Total symbol samples (Tu + Tg)
    int ns;                  // OFDM symbols per transmission frame
    int nsSdc;               // Number of SDC symbols in frame 0
    int framesPerSuperframe; // M_TF: 3 for A-D, 4 for E
    int interleaverDepthLong;// D: 5 for A-D, 6 for E
    int x;                   // Gain pilot freq shift per symbol
    int y;                   // Gain pilot time period
    int k0;                  // Gain pilot base offset
    int q1024;               // Gain pilot quadratic term (A-D)
    int facCells;            // 65 for A-D, 244 for E
    int facBits;             // 72 for A-D, 116 for E
    double bbRateHz;         // 48000.0 for A-D, 192000.0 for E
};

struct PilotCell {
    int k;
    int phase1024;
};

struct CellCoord {
    int s; // Symbol index within frame (0 .. Ns-1)
    int k; // Carrier index (kMin .. kMax)
};

struct CellInfo {
    CellType type = CellType::Unused;
    std::complex<float> pilotVal{0.0f, 0.0f};
    float boost = 1.0f;
};

struct PunctRate {
    int rx; // Numerator
    int ry; // Denominator
    // 6 rows (b0..b5), pattern length = rx (bit 0 = col 0 .. bit rx-1 = col rx-1)
    uint8_t rowMask[6];
};

struct MscCodeConfig {
    int numLevels;          // 1 (4-QAM), 2 (16-QAM), 3 (64-QAM)
    int rateIdx[3];         // Indices into getPunctRate()
    int ryLcm;              // RY_lcm from ETSI Tables 29-32
};

// Normative ETSI ES 201 980 Table 47, 49, 50, 58, 60
const ModeParams& getModeParams(Mode m);
bool isValidSpecOcc(Mode m, int specOcc);
bool getCarrierBounds(Mode m, int specOcc, int& kMin, int& kMax);
bool isUnusedCarrier(Mode m, int k);
float specOccToBandwidthKhz(Mode m, int specOcc);

// Normative Tables 51-57 (Frequency & Time Reference cells)
const std::vector<PilotCell>& getFreqPilots(Mode m);
const std::vector<PilotCell>& getTimePilots(Mode m);

// Normative Clause 8.4.4, Tables 58-60 & 8.4.4.3.2-8.4.4.3.6 (Gain Reference cells)
bool isGainPilot(Mode m, int s, int k, int specOcc);
std::complex<float> getGainPilotValue(Mode m, int s, int k, int specOcc);

// Normative Clause 8.4.5, Table 61 (Mode E AFS reference cells, frame0 s=4 & frame3 s=39)
bool getAfsPilotValue(Mode m, int frameInSuperframe, int s, int k, std::complex<float>& outVal);

// Normative Clause 8.5.2, Tables 62-66 (FAC cell coordinates)
const std::vector<CellCoord>& getFacCells(Mode m);

// Normative Table 21 (SDC data field bytes) & Table 25 (N_SDC cells)
int getSdcDataBytes(Mode m, int specOcc, int sdcMode);
int getSdcCellCount(Mode m, int specOcc);

// Normative Tables 41-45 (N_MUX, N_L)
void getMscCellCounts(Mode m, int specOcc, int& nMux, int& nLoss);

// Build complete per-frame cell map (indexed by [s][k - kMin]) + ordered cell lists
struct FrameCellMap {
    Mode mode = Mode::B;
    int specOcc = 3;
    int frameIdx = 0; // 0 .. framesPerSuperframe-1
    int kMin = -103;
    int kMax = 103;
    int numCarriers = 207;
    int ns = 15;
    std::vector<CellInfo> grid; // size = ns * numCarriers
    std::vector<CellCoord> facCells;
    std::vector<CellCoord> sdcCells; // populated when frameIdx == 0
    std::vector<CellCoord> mscCells;

    const CellInfo& at(int s, int k) const {
        return grid[static_cast<size_t>(s * numCarriers + (k - kMin))];
    }
    CellInfo& at(int s, int k) {
        return grid[static_cast<size_t>(s * numCarriers + (k - kMin))];
    }
};

FrameCellMap buildFrameCellMap(Mode m, int specOcc, int frameIdx);

// Puncturing Rate Indices (ETSI Table 27)
enum PunctRateId : int {
    PR_1_6  = 0,
    PR_1_4  = 1,
    PR_3_10 = 2,
    PR_1_3  = 3,
    PR_4_11 = 4,
    PR_2_5  = 5,
    PR_1_2  = 6,
    PR_4_7  = 7,
    PR_3_5  = 8,
    PR_2_3  = 9,
    PR_8_11 = 10,
    PR_3_4  = 11,
    PR_4_5  = 12,
    PR_7_8  = 13,
    PR_8_9  = 14
};

const PunctRate& getPunctRate(int rateId);
// Tail puncturing pattern (ETSI Table 28, rp = 0..11, 6 rows x 6 tail steps)
const uint8_t* getTailPunctMask(int rp);

// Normative Tables 29-32 (MSC SM code rate combinations)
MscCodeConfig getMscCodeConfig(Mode m, int mscMode, int protLevel);

// Language & Programme Type names (ETSI Tables 18-19)
const char* getLanguageName(int langCode);
const char* getProgramTypeName(int ptyCode);

} // namespace Drm
} // namespace RTLSDR
