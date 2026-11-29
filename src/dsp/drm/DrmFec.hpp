#pragma once

#include "DrmTables.hpp"
#include <complex>
#include <cstdint>
#include <vector>

namespace RTLSDR {
namespace Drm {

// Normative ETSI ES 201 980 Annex D CRCs (init all-1s, final 1's complement)
uint8_t  calcCrc8(const uint8_t* bits, size_t numBits);
uint16_t calcCrc16(const uint8_t* bits, size_t numBits);
uint8_t  calcCrc8Bytes(const uint8_t* bytes, size_t numBytes);
uint16_t calcCrc16Bytes(const uint8_t* bytes, size_t numBytes);

// Normative ETSI ES 201 980 Clause 7.2.2 Energy Dispersal (P(X) = X^9 + X^5 + 1)
// In-place XOR with PRBS starting from all-1s initialization
void applyEnergyDispersal(std::vector<uint8_t>& bits);

// Normative ETSI ES 201 980 Clause 7.3.3 & 7.6 Interleaver Permutation Pi(i)
std::vector<int> buildInterleaverPerm(int xIn, int t0);

// Normative ETSI ES 201 980 Clause 7.3.2 Convolutional Encoder & Soft-Decision Viterbi Decoder
// Mother code: K=7, rate 1/6, G = {0133, 0171, 0145, 0133, 0171, 0145}, 6 zero tail bits
// Convention for LLR: positive => bit 0 more likely, negative => bit 1 more likely
std::vector<uint8_t> convEncode(
    const std::vector<uint8_t>& inBits,
    int rateIdPartA, int numBitsPartA,
    int rateIdPartB,
    bool useTailTable, int rpTail);

std::vector<uint8_t> viterbiDecode(
    const std::vector<float>& codedLlrs,
    int totalInfoBits,
    int rateIdPartA, int numBitsPartA,
    int rateIdPartB,
    bool useTailTable, int rpTail,
    std::vector<uint8_t>* outReencoded = nullptr);

// --- High-level Channel Coding (ETSI Clause 7.3 - 7.5) ---

// FAC: 4-QAM, rate 3/5 (Modes A-D: 72 bits -> 65 cells) or rate 1/4 (Mode E: 116 bits -> 244 cells)
std::vector<std::complex<float>> encodeFacCells(Mode m, const std::vector<uint8_t>& facBits);
std::vector<uint8_t> decodeFacCells(Mode m,
                                    const std::vector<std::complex<float>>& eqCells,
                                    const std::vector<float>& csiPow);

// SDC: 4-QAM (sdcMode=1) or 16-QAM (sdcMode=0), EEP SM
std::vector<std::complex<float>> encodeSdcCells(Mode m, int specOcc, int sdcMode,
                                                const std::vector<uint8_t>& sdcBits);
std::vector<uint8_t> decodeSdcCells(Mode m, int specOcc, int sdcMode,
                                    const std::vector<std::complex<float>>& eqCells,
                                    const std::vector<float>& csiPow);

// MSC: 4-QAM (Mode E), 16-QAM SM, or 64-QAM SM (EEP or UEP)
struct MscFrameParams {
    Mode mode = Mode::B;
    int specOcc = 3;
    int mscMode = 3;   // 3=16-QAM (A-D) / 4-QAM (E); 0=64-QAM (A-D) / 16-QAM (E)
    int protA = 0;
    int protB = 0;
    int bytesA = 0;    // Total bytes in Part A across all streams (0 for EEP)
    int nMux = 2337;
    int n1 = 0;        // Higher protected cells
    int n2 = 2337;     // Lower protected cells
    int l1 = 0;        // Higher protected bits
    int l2 = 0;        // Lower protected bits
    int lMux = 0;      // Total net bits L1 + L2
};

MscFrameParams computeMscParams(Mode m, int specOcc, int mscMode, int protA, int protB, int bytesA);

std::vector<std::complex<float>> encodeMscCells(const MscFrameParams& p,
                                                const std::vector<uint8_t>& mscBits);

std::vector<uint8_t> decodeMscCells(const MscFrameParams& p,
                                    const std::vector<std::complex<float>>& eqCells,
                                    const std::vector<float>& csiPow,
                                    int msdIterations = 2);

// Normative ETSI Clause 7.6 MSC Cell Interleaver / De-interleaver
class MscCellDeinterleaver {
public:
    void configure(int nMux, bool longInterleaving, int longDepthD);
    void reset();
    // Feed one received multiplex frame of nMux equalized cells & CSI power.
    // Returns true once delay line is primed and outputs one de-interleaved multiplex frame.
    bool process(const std::vector<std::complex<float>>& rxCells,
                 const std::vector<float>& rxCsi,
                 std::vector<std::complex<float>>& outCells,
                 std::vector<float>& outCsi);

private:
    int nMux_ = 0;
    int depth_ = 1; // 1 for short, D (5 or 6) for long
    std::vector<int> perm_;
    std::vector<std::vector<std::complex<float>>> cellHist_;
    std::vector<std::vector<float>> csiHist_;
    int framesSeen_ = 0;
};

class MscCellInterleaver {
public:
    void configure(int nMux, bool longInterleaving, int longDepthD);
    void reset();
    std::vector<std::complex<float>> process(const std::vector<std::complex<float>>& inCells);

private:
    int nMux_ = 0;
    int depth_ = 1;
    std::vector<int> perm_;
    std::vector<std::vector<std::complex<float>>> hist_;
    int writeIdx_ = 0;
};

} // namespace Drm
} // namespace RTLSDR
