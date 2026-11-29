#include "DrmFec.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace RTLSDR {
namespace Drm {

static constexpr float kInvSqrt2  = 0.70710678118654752440f;
static constexpr float kInvSqrt10 = 0.31622776601683793320f;
static constexpr float kInvSqrt42 = 0.15430334996209191398f;

// ============================================================================
// Normative ETSI ES 201 980 Annex D CRCs
// ============================================================================

uint8_t calcCrc8(const uint8_t* bits, size_t numBits) {
    // G8(x) = x^8 + x^4 + x^3 + x^2 + 1 => 0x1D
    uint8_t reg = 0xFF;
    for (size_t i = 0; i < numBits; ++i) {
        uint8_t fb = ((reg >> 7) ^ (bits[i] & 1)) & 1;
        reg = static_cast<uint8_t>(reg << 1);
        if (fb) reg ^= 0x1D;
    }
    return static_cast<uint8_t>(reg ^ 0xFF);
}

uint16_t calcCrc16(const uint8_t* bits, size_t numBits) {
    // G16(x) = x^16 + x^12 + x^5 + 1 => 0x1021
    uint16_t reg = 0xFFFF;
    for (size_t i = 0; i < numBits; ++i) {
        uint16_t fb = ((reg >> 15) ^ (bits[i] & 1)) & 1;
        reg = static_cast<uint16_t>(reg << 1);
        if (fb) reg ^= 0x1021;
    }
    return static_cast<uint16_t>(reg ^ 0xFFFF);
}

uint8_t calcCrc8Bytes(const uint8_t* bytes, size_t numBytes) {
    uint8_t reg = 0xFF;
    for (size_t i = 0; i < numBytes; ++i) {
        reg ^= bytes[i];
        for (int b = 0; b < 8; ++b) {
            if (reg & 0x80) reg = static_cast<uint8_t>((reg << 1) ^ 0x1D);
            else            reg = static_cast<uint8_t>(reg << 1);
        }
    }
    return static_cast<uint8_t>(reg ^ 0xFF);
}

uint16_t calcCrc16Bytes(const uint8_t* bytes, size_t numBytes) {
    uint16_t reg = 0xFFFF;
    for (size_t i = 0; i < numBytes; ++i) {
        reg ^= static_cast<uint16_t>(bytes[i]) << 8;
        for (int b = 0; b < 8; ++b) {
            if (reg & 0x8000) reg = static_cast<uint16_t>((reg << 1) ^ 0x1021);
            else              reg = static_cast<uint16_t>(reg << 1);
        }
    }
    return static_cast<uint16_t>(reg ^ 0xFFFF);
}

// ============================================================================
// Normative ETSI ES 201 980 Clause 7.2.2 Energy Dispersal (P(X) = X^9 + X^5 + 1)
// Verified against Table 26: first 16 bits = 0000011110111110
// ============================================================================

void applyEnergyDispersal(std::vector<uint8_t>& bits) {
    // 9-bit shift register initialized to all 1s (bit 0 = stage 1, bit 8 = stage 9)
    // Feedback = stage 5 XOR stage 9 -> shifted into stage 1 AND output as PRBS bit!
    uint16_t sr = 0x1FF;
    for (auto& b : bits) {
        uint8_t out = static_cast<uint8_t>(((sr >> 4) ^ (sr >> 8)) & 1u);
        sr = static_cast<uint16_t>(((sr << 1) | out) & 0x1FFu);
        b ^= out;
    }
}

// ============================================================================
// Normative ETSI ES 201 980 Clause 7.3.3 & 7.6 Interleaver Permutation Pi(i)
// ============================================================================

std::vector<int> buildInterleaverPerm(int xIn, int t0) {
    std::vector<int> pi;
    if (xIn <= 0) return pi;
    pi.resize(static_cast<size_t>(xIn));
    int s = 1;
    while (s < xIn) s <<= 1;
    int q = std::max(0, s / 4 - 1);
    pi[0] = 0;
    for (int i = 1; i < xIn; ++i) {
        int val = (t0 * pi[static_cast<size_t>(i - 1)] + q) % s;
        while (val >= xIn) {
            val = (t0 * val + q) % s;
        }
        pi[static_cast<size_t>(i)] = val;
    }
    return pi;
}

// ============================================================================
// Normative ETSI ES 201 980 Clause 7.3.2 Mother Code & Viterbi Decoder
// ============================================================================

namespace {

// Generator polynomials (Clause 7.3.2, Figure 25):
// b0 = a_i ^ a_{i-2} ^ a_{i-3} ^ a_{i-5} ^ a_{i-6}  (octal 133 -> bit6..bit0 = 1011011 = 0x5B? Wait:)
// Bit index d in mask corresponds to a_{i-d} (d=0 is current input a_i, d=6 is oldest a_{i-6}):
// b0: d in {0,2,3,5,6} -> (1<<0)|(1<<2)|(1<<3)|(1<<5)|(1<<6) = 0x6D (octal 155 reversed = 133 MSb-first!)
// b1: d in {0,1,2,3,6} -> (1<<0)|(1<<1)|(1<<2)|(1<<3)|(1<<6) = 0x4F (octal 171 MSb-first!)
// b2: d in {0,1,4,6}   -> (1<<0)|(1<<1)|(1<<4)|(1<<6)       = 0x53 (octal 145 MSb-first!)
// b3 = b0, b4 = b1, b5 = b2
static constexpr uint8_t kGenMask[6] = { 0x6D, 0x4F, 0x53, 0x6D, 0x4F, 0x53 };

static inline uint8_t parity7(uint8_t x) {
    x ^= static_cast<uint8_t>(x >> 4);
    x ^= static_cast<uint8_t>(x >> 2);
    x ^= static_cast<uint8_t>(x >> 1);
    return x & 1u;
}

// Precomputed 64-state transition outputs: outBits[state][inBit] = 6-bit mask (bit r = b_r)
// State encodes (a_{i-1} at bit 0, a_{i-2} at bit 1, ..., a_{i-6} at bit 5)
// Combined 7-bit word = (state << 1) | inBit => bit d is a_{i-d}!
struct TrellisTable {
    uint8_t outMask[64][2];
    uint8_t nextState[64][2];
    uint8_t prevState[64][2]; // two predecessor states leading to `st`
    uint8_t prevInBit[64];    // input bit that produced `st` (bit 0 of st!)

    TrellisTable() {
        for (int st = 0; st < 64; ++st) {
            for (int u = 0; u < 2; ++u) {
                uint8_t word = static_cast<uint8_t>((st << 1) | u);
                uint8_t mask = 0;
                for (int r = 0; r < 6; ++r) {
                    if (parity7(static_cast<uint8_t>(word & kGenMask[r]))) {
                        mask |= static_cast<uint8_t>(1u << r);
                    }
                }
                outMask[st][u] = mask;
                nextState[st][u] = static_cast<uint8_t>(word & 0x3Fu);
            }
            // Predecessors of `st`: `st` was formed by ((prev << 1) | u) & 0x3F
            prevInBit[st] = static_cast<uint8_t>(st & 1u);
            prevState[st][0] = static_cast<uint8_t>(st >> 1);
            prevState[st][1] = static_cast<uint8_t>((st >> 1) | 32);
        }
    }
};

static const TrellisTable& getTrellis() {
    static const TrellisTable kT;
    return kT;
}

// Build per-step 6-bit puncturing mask for `totalInfoBits + 6` trellis steps
static std::vector<uint8_t> buildStepPunctMasks(
    int totalInfoBits,
    int rateIdPartA, int numBitsPartA,
    int rateIdPartB,
    bool useTailTable, int rpTail)
{
    const int totalSteps = totalInfoBits + 6;
    std::vector<uint8_t> masks(static_cast<size_t>(totalSteps), 0);

    const auto& pA = getPunctRate(rateIdPartA);
    const auto& pB = getPunctRate(rateIdPartB);
    const uint8_t* tailM = getTailPunctMask(rpTail);

    for (int i = 0; i < totalInfoBits; ++i) {
        const PunctRate& pr = (i < numBitsPartA) ? pA : pB;
        int col = (i < numBitsPartA) ? (i % pr.rx) : ((i - numBitsPartA) % pr.rx);
        uint8_t m = 0;
        for (int r = 0; r < 6; ++r) {
            if ((pr.rowMask[r] >> col) & 1u) m |= static_cast<uint8_t>(1u << r);
        }
        masks[static_cast<size_t>(i)] = m;
    }

    for (int t = 0; t < 6; ++t) {
        uint8_t m = 0;
        if (useTailTable) {
            for (int r = 0; r < 6; ++r) {
                if ((tailM[r] >> t) & 1u) m |= static_cast<uint8_t>(1u << r);
            }
        } else {
            // FAC punctures all bits including tailbits with the regular pattern (Page 99)
            int idx = totalInfoBits + t;
            int col = idx % pB.rx;
            for (int r = 0; r < 6; ++r) {
                if ((pB.rowMask[r] >> col) & 1u) m |= static_cast<uint8_t>(1u << r);
            }
        }
        masks[static_cast<size_t>(totalInfoBits + t)] = m;
    }

    return masks;
}

} // anonymous namespace

std::vector<uint8_t> convEncode(
    const std::vector<uint8_t>& inBits,
    int rateIdPartA, int numBitsPartA,
    int rateIdPartB,
    bool useTailTable, int rpTail)
{
    const auto& tr = getTrellis();
    const int nInfo = static_cast<int>(inBits.size());
    auto pMasks = buildStepPunctMasks(nInfo, rateIdPartA, numBitsPartA, rateIdPartB, useTailTable, rpTail);

    std::vector<uint8_t> out;
    out.reserve(static_cast<size_t>(nInfo * 3));

    uint8_t st = 0;
    for (int i = 0; i < nInfo + 6; ++i) {
        uint8_t u = (i < nInfo) ? (inBits[static_cast<size_t>(i)] & 1u) : 0u;
        uint8_t om = tr.outMask[st][u];
        uint8_t pm = pMasks[static_cast<size_t>(i)];
        for (int r = 0; r < 6; ++r) {
            if ((pm >> r) & 1u) {
                out.push_back(static_cast<uint8_t>((om >> r) & 1u));
            }
        }
        st = tr.nextState[st][u];
    }
    return out;
}

std::vector<uint8_t> viterbiDecode(
    const std::vector<float>& codedLlrs,
    int totalInfoBits,
    int rateIdPartA, int numBitsPartA,
    int rateIdPartB,
    bool useTailTable, int rpTail,
    std::vector<uint8_t>* outReencoded)
{
    const auto& tr = getTrellis();
    const int totalSteps = totalInfoBits + 6;
    auto pMasks = buildStepPunctMasks(totalInfoBits, rateIdPartA, numBitsPartA, rateIdPartB, useTailTable, rpTail);

    // Traceback bits: 64 states per step -> 8 bytes (uint64_t) per step
    std::vector<uint64_t> tb(static_cast<size_t>(totalSteps), 0);

    static constexpr float kNegInf = -1e30f;
    float pmPrev[64];
    float pmCurr[64];
    for (int s = 0; s < 64; ++s) pmPrev[s] = kNegInf;
    pmPrev[0] = 0.0f;

    size_t llrPos = 0;
    for (int i = 0; i < totalSteps; ++i) {
        uint8_t pm = pMasks[static_cast<size_t>(i)];
        float stepLlr[6] = { 0, 0, 0, 0, 0, 0 };
        for (int r = 0; r < 6; ++r) {
            if ((pm >> r) & 1u) {
                if (llrPos < codedLlrs.size()) {
                    stepLlr[r] = codedLlrs[llrPos++];
                }
            }
        }

        // Only 8 unique 3-bit outputs exist (since g3=g0, g4=g1, g5=g2), so combine paired LLRs!
        const float w0 = stepLlr[0] + stepLlr[3];
        const float w1 = stepLlr[1] + stepLlr[4];
        const float w2 = stepLlr[2] + stepLlr[5];

        float bm[8];
        for (int c = 0; c < 8; ++c) {
            float m0 = (c & 1) ? -w0 : w0;
            float m1 = (c & 2) ? -w1 : w1;
            float m2 = (c & 4) ? -w2 : w2;
            bm[c] = m0 + m1 + m2;
        }

        const bool isTail = (i >= totalInfoBits);
        uint64_t tbRow = 0;

        for (int st = 0; st < 64; ++st) {
            uint8_t u = tr.prevInBit[st];
            if (isTail && u != 0) {
                pmCurr[st] = kNegInf;
                continue;
            }
            uint8_t p0 = tr.prevState[st][0];
            uint8_t p1 = tr.prevState[st][1];
            uint8_t c0 = static_cast<uint8_t>(tr.outMask[p0][u] & 0x07u);
            uint8_t c1 = static_cast<uint8_t>(tr.outMask[p1][u] & 0x07u);

            float m0 = pmPrev[p0] + bm[c0];
            float m1 = pmPrev[p1] + bm[c1];
            if (m1 > m0) {
                pmCurr[st] = m1;
                tbRow |= (uint64_t(1) << st);
            } else {
                pmCurr[st] = m0;
            }
        }
        tb[static_cast<size_t>(i)] = tbRow;
        for (int s = 0; s < 64; ++s) pmPrev[s] = pmCurr[s];
    }

    // Traceback from terminated state 0
    std::vector<uint8_t> decoded(static_cast<size_t>(totalInfoBits), 0);
    uint8_t st = 0;
    for (int i = totalSteps - 1; i >= 0; --i) {
        uint8_t u = tr.prevInBit[st];
        if (i < totalInfoBits) {
            decoded[static_cast<size_t>(i)] = u;
        }
        uint8_t sel = static_cast<uint8_t>((tb[static_cast<size_t>(i)] >> st) & 1u);
        st = tr.prevState[st][sel];
    }

    if (outReencoded) {
        *outReencoded = convEncode(decoded, rateIdPartA, numBitsPartA, rateIdPartB, useTailTable, rpTail);
    }

    return decoded;
}

// ============================================================================
// Normative QAM Constellations (ETSI Figures 26, 29, 30) & Soft LLR Demappers
// ============================================================================

namespace {

static constexpr float kSqrt2 = 1.4142135623730950488f;

// 4-QAM (Figure 30): bit 0 -> +1a, bit 1 -> -1a
static inline float map4QamAxis(uint8_t b0) {
    return b0 ? -kInvSqrt2 : kInvSqrt2;
}

// 16-QAM SM (Figure 29): (b0, b1) -> level * 1/sqrt(10)
// -3a: (1,1), -1a: (0,1), +1a: (1,0), +3a: (0,0)
static constexpr float k16Levels[4] = {
    +3.0f * kInvSqrt10, // (b0=0, b1=0) -> idx 0
    -1.0f * kInvSqrt10, // (b0=0, b1=1) -> idx 1
    +1.0f * kInvSqrt10, // (b0=1, b1=0) -> idx 2
    -3.0f * kInvSqrt10  // (b0=1, b1=1) -> idx 3
};

// 64-QAM SM (Figure 26): (b0, b1, b2) -> level * 1/sqrt(42)
// -7a:(1,1,1), -5a:(0,1,1), -3a:(1,0,1), -1a:(0,0,1),
// +1a:(1,1,0), +3a:(0,1,0), +5a:(1,0,0), +7a:(0,0,0)
static constexpr float k64Levels[8] = {
    +7.0f * kInvSqrt42, // (0,0,0) = 0
    -1.0f * kInvSqrt42, // (0,0,1) = 1
    +3.0f * kInvSqrt42, // (0,1,0) = 2
    -5.0f * kInvSqrt42, // (0,1,1) = 3
    +5.0f * kInvSqrt42, // (1,0,0) = 4
    -3.0f * kInvSqrt42, // (1,0,1) = 5
    +1.0f * kInvSqrt42, // (1,1,0) = 6
    -7.0f * kInvSqrt42  // (1,1,1) = 7
};

// Max-Log-MAP 1D axis LLR for bit `level` given optional known bits in other levels
// Positive LLR => bit 0 more likely; negative LLR => bit 1 more likely.
static inline float demap16AxisLlr(float v, float csi, int level, int knownB0, int knownB1) {
    float minD0 = 1e30f;
    float minD1 = 1e30f;
    for (int idx = 0; idx < 4; ++idx) {
        int b0 = (idx >> 1) & 1;
        int b1 = idx & 1;
        if (knownB0 >= 0 && b0 != knownB0) continue;
        if (knownB1 >= 0 && b1 != knownB1) continue;
        float d = v - k16Levels[idx];
        float d2 = d * d;
        int targetBit = (level == 0) ? b0 : b1;
        if (targetBit == 0) { if (d2 < minD0) minD0 = d2; }
        else                { if (d2 < minD1) minD1 = d2; }
    }
    return csi * (minD1 - minD0);
}

static inline float demap64AxisLlr(float v, float csi, int level, int kb0, int kb1, int kb2) {
    float minD0 = 1e30f;
    float minD1 = 1e30f;
    for (int idx = 0; idx < 8; ++idx) {
        int b0 = (idx >> 2) & 1;
        int b1 = (idx >> 1) & 1;
        int b2 = idx & 1;
        if (kb0 >= 0 && b0 != kb0) continue;
        if (kb1 >= 0 && b1 != kb1) continue;
        if (kb2 >= 0 && b2 != kb2) continue;
        float d = v - k64Levels[idx];
        float d2 = d * d;
        int targetBit = (level == 0) ? b0 : ((level == 1) ? b1 : b2);
        if (targetBit == 0) { if (d2 < minD0) minD0 = d2; }
        else                { if (d2 < minD1) minD1 = d2; }
    }
    return csi * (minD1 - minD0);
}

static std::vector<uint8_t> bitInterleave(const std::vector<uint8_t>& v, const std::vector<int>& pi) {
    std::vector<uint8_t> y(pi.size(), 0);
    for (size_t i = 0; i < pi.size(); ++i) {
        y[i] = v[static_cast<size_t>(pi[i])];
    }
    return y;
}

static std::vector<float> bitDeinterleave(const std::vector<float>& y, const std::vector<int>& pi) {
    std::vector<float> v(pi.size(), 0.0f);
    for (size_t i = 0; i < pi.size(); ++i) {
        v[static_cast<size_t>(pi[i])] = y[i];
    }
    return v;
}

} // anonymous namespace

// ============================================================================
// FAC Channel Coding (ETSI Clause 7.5.3, Tables 39 & 40)
// ============================================================================

std::vector<std::complex<float>> encodeFacCells(Mode m, const std::vector<uint8_t>& facBits) {
    const auto& mp = getModeParams(m);
    std::vector<uint8_t> scram = facBits;
    scram.resize(static_cast<size_t>(mp.facBits), 0);
    applyEnergyDispersal(scram);

    int rateId = (m == Mode::E) ? PR_1_4 : PR_3_5;
    // FAC punctures all bits (including tail) with Table 27 pattern (Clause 7.3.2, Page 99)
    auto coded = convEncode(scram, rateId, 0, rateId, false, 0);
    coded.resize(static_cast<size_t>(2 * mp.facCells), 0);

    auto pi = buildInterleaverPerm(2 * mp.facCells, 21);
    auto y = bitInterleave(coded, pi);

    std::vector<std::complex<float>> cells(static_cast<size_t>(mp.facCells));
    for (int i = 0; i < mp.facCells; ++i) {
        cells[static_cast<size_t>(i)] = {
            map4QamAxis(y[static_cast<size_t>(2 * i)]),
            map4QamAxis(y[static_cast<size_t>(2 * i + 1)])
        };
    }
    return cells;
}

std::vector<uint8_t> decodeFacCells(Mode m,
                                    const std::vector<std::complex<float>>& eqCells,
                                    const std::vector<float>& csiPow)
{
    const auto& mp = getModeParams(m);
    const int nCells = mp.facCells;
    if (static_cast<int>(eqCells.size()) < nCells) return {};

    std::vector<float> yLlr(static_cast<size_t>(2 * nCells), 0.0f);
    for (int i = 0; i < nCells; ++i) {
        float csi = (i < static_cast<int>(csiPow.size())) ? csiPow[static_cast<size_t>(i)] : 1.0f;
        // For 4-QAM: bit 0 => +a, bit 1 => -a, so LLR ~ 4*a*csi*Re/Im
        yLlr[static_cast<size_t>(2 * i)]     = 2.0f * kSqrt2 * csi * eqCells[static_cast<size_t>(i)].real();
        yLlr[static_cast<size_t>(2 * i + 1)] = 2.0f * kSqrt2 * csi * eqCells[static_cast<size_t>(i)].imag();
    }

    auto pi = buildInterleaverPerm(2 * nCells, 21);
    auto vLlr = bitDeinterleave(yLlr, pi);

    int rateId = (m == Mode::E) ? PR_1_4 : PR_3_5;
    auto dec = viterbiDecode(vLlr, mp.facBits, rateId, 0, rateId, false, 0);
    applyEnergyDispersal(dec);
    return dec;
}

// ============================================================================
// SDC Channel Coding (ETSI Clause 7.5.2, Tables 36-38)
// ============================================================================

std::vector<std::complex<float>> encodeSdcCells(Mode m, int specOcc, int sdcMode,
                                                const std::vector<uint8_t>& sdcBits)
{
    const int nCells = getSdcCellCount(m, specOcc);
    if (nCells <= 0) return {};

    const bool is16Qam = (m != Mode::E && sdcMode == 0);
    const int numLevels = is16Qam ? 2 : 1;
    int rateIds[2] = { PR_1_2, PR_2_3 };
    if (m == Mode::E) {
        rateIds[0] = (sdcMode == 0) ? PR_1_2 : PR_1_4;
    } else if (is16Qam) {
        rateIds[0] = PR_1_3;
        rateIds[1] = PR_2_3;
    } else {
        rateIds[0] = PR_1_2;
    }

    int mBits[2] = { 0, 0 };
    int rTail[2] = { 0, 0 };
    int totalL = 0;
    for (int p = 0; p < numLevels; ++p) {
        const auto& pr = getPunctRate(rateIds[p]);
        int blocks = (2 * nCells - 12) / pr.ry;
        mBits[p] = pr.rx * blocks;
        rTail[p] = (2 * nCells - 12) - pr.ry * blocks;
        totalL += mBits[p];
    }

    std::vector<uint8_t> scram = sdcBits;
    scram.resize(static_cast<size_t>(totalL), 0);
    applyEnergyDispersal(scram);

    std::vector<uint8_t> yLevel[2];
    int offset = 0;
    for (int p = 0; p < numLevels; ++p) {
        std::vector<uint8_t> xp(scram.begin() + offset, scram.begin() + offset + mBits[p]);
        offset += mBits[p];
        auto vp = convEncode(xp, rateIds[p], 0, rateIds[p], true, rTail[p]);
        vp.resize(static_cast<size_t>(2 * nCells), 0);
        int t0 = is16Qam ? (p == 0 ? 13 : 21) : 21;
        auto pi = buildInterleaverPerm(2 * nCells, t0);
        yLevel[p] = bitInterleave(vp, pi);
    }

    std::vector<std::complex<float>> cells(static_cast<size_t>(nCells));
    if (!is16Qam) {
        for (int i = 0; i < nCells; ++i) {
            cells[static_cast<size_t>(i)] = {
                map4QamAxis(yLevel[0][static_cast<size_t>(2 * i)]),
                map4QamAxis(yLevel[0][static_cast<size_t>(2 * i + 1)])
            };
        }
    } else {
        for (int i = 0; i < nCells; ++i) {
            int iIdx = (yLevel[0][static_cast<size_t>(2 * i)] << 1) | yLevel[1][static_cast<size_t>(2 * i)];
            int qIdx = (yLevel[0][static_cast<size_t>(2 * i + 1)] << 1) | yLevel[1][static_cast<size_t>(2 * i + 1)];
            cells[static_cast<size_t>(i)] = { k16Levels[iIdx], k16Levels[qIdx] };
        }
    }
    return cells;
}

std::vector<uint8_t> decodeSdcCells(Mode m, int specOcc, int sdcMode,
                                    const std::vector<std::complex<float>>& eqCells,
                                    const std::vector<float>& csiPow)
{
    const int nCells = getSdcCellCount(m, specOcc);
    if (nCells <= 0 || static_cast<int>(eqCells.size()) < nCells) return {};

    const bool is16Qam = (m != Mode::E && sdcMode == 0);
    const int numLevels = is16Qam ? 2 : 1;
    int rateIds[2] = { PR_1_2, PR_2_3 };
    if (m == Mode::E) {
        rateIds[0] = (sdcMode == 0) ? PR_1_2 : PR_1_4;
    } else if (is16Qam) {
        rateIds[0] = PR_1_3;
        rateIds[1] = PR_2_3;
    } else {
        rateIds[0] = PR_1_2;
    }

    int mBits[2] = { 0, 0 };
    int rTail[2] = { 0, 0 };
    for (int p = 0; p < numLevels; ++p) {
        const auto& pr = getPunctRate(rateIds[p]);
        int blocks = (2 * nCells - 12) / pr.ry;
        mBits[p] = pr.rx * blocks;
        rTail[p] = (2 * nCells - 12) - pr.ry * blocks;
    }

    std::vector<uint8_t> decLevels[2];
    if (!is16Qam) {
        std::vector<float> yLlr(static_cast<size_t>(2 * nCells));
        for (int i = 0; i < nCells; ++i) {
            float csi = (i < static_cast<int>(csiPow.size())) ? csiPow[static_cast<size_t>(i)] : 1.0f;
            yLlr[static_cast<size_t>(2 * i)]     = 2.0f * kSqrt2 * csi * eqCells[static_cast<size_t>(i)].real();
            yLlr[static_cast<size_t>(2 * i + 1)] = 2.0f * kSqrt2 * csi * eqCells[static_cast<size_t>(i)].imag();
        }
        auto pi = buildInterleaverPerm(2 * nCells, 21);
        auto vLlr = bitDeinterleave(yLlr, pi);
        decLevels[0] = viterbiDecode(vLlr, mBits[0], rateIds[0], 0, rateIds[0], true, rTail[0]);
    } else {
        auto pi0 = buildInterleaverPerm(2 * nCells, 13);
        auto pi1 = buildInterleaverPerm(2 * nCells, 21);
        std::vector<uint8_t> yHat0(static_cast<size_t>(2 * nCells), 0);
        std::vector<uint8_t> yHat1(static_cast<size_t>(2 * nCells), 0);

        for (int iter = 0; iter < 2; ++iter) {
            // Level 0
            std::vector<float> yLlr0(static_cast<size_t>(2 * nCells));
            for (int i = 0; i < nCells; ++i) {
                float csi = (i < static_cast<int>(csiPow.size())) ? csiPow[static_cast<size_t>(i)] : 1.0f;
                int kb1I = (iter > 0) ? yHat1[static_cast<size_t>(2 * i)] : -1;
                int kb1Q = (iter > 0) ? yHat1[static_cast<size_t>(2 * i + 1)] : -1;
                yLlr0[static_cast<size_t>(2 * i)]     = demap16AxisLlr(eqCells[static_cast<size_t>(i)].real(), csi, 0, -1, kb1I);
                yLlr0[static_cast<size_t>(2 * i + 1)] = demap16AxisLlr(eqCells[static_cast<size_t>(i)].imag(), csi, 0, -1, kb1Q);
            }
            auto vLlr0 = bitDeinterleave(yLlr0, pi0);
            std::vector<uint8_t> reenc0;
            decLevels[0] = viterbiDecode(vLlr0, mBits[0], rateIds[0], 0, rateIds[0], true, rTail[0], &reenc0);
            reenc0.resize(static_cast<size_t>(2 * nCells), 0);
            yHat0 = bitInterleave(reenc0, pi0);

            // Level 1 (using hard decisions from Level 0!)
            std::vector<float> yLlr1(static_cast<size_t>(2 * nCells));
            for (int i = 0; i < nCells; ++i) {
                float csi = (i < static_cast<int>(csiPow.size())) ? csiPow[static_cast<size_t>(i)] : 1.0f;
                yLlr1[static_cast<size_t>(2 * i)]     = demap16AxisLlr(eqCells[static_cast<size_t>(i)].real(), csi, 1, yHat0[static_cast<size_t>(2 * i)], -1);
                yLlr1[static_cast<size_t>(2 * i + 1)] = demap16AxisLlr(eqCells[static_cast<size_t>(i)].imag(), csi, 1, yHat0[static_cast<size_t>(2 * i + 1)], -1);
            }
            auto vLlr1 = bitDeinterleave(yLlr1, pi1);
            std::vector<uint8_t> reenc1;
            decLevels[1] = viterbiDecode(vLlr1, mBits[1], rateIds[1], 0, rateIds[1], true, rTail[1], &reenc1);
            reenc1.resize(static_cast<size_t>(2 * nCells), 0);
            yHat1 = bitInterleave(reenc1, pi1);
        }
    }

    std::vector<uint8_t> out;
    out.reserve(static_cast<size_t>(mBits[0] + mBits[1]));
    for (int p = 0; p < numLevels; ++p) {
        out.insert(out.end(), decLevels[p].begin(), decLevels[p].end());
    }
    applyEnergyDispersal(out);
    return out;
}

// ============================================================================
// MSC Channel Coding (ETSI Clause 7.2.1.1, 7.3, 7.5.1 — SM 4/16/64-QAM, EEP/UEP)
// ============================================================================

MscFrameParams computeMscParams(Mode m, int specOcc, int mscMode, int protA, int protB, int bytesA) {
    MscFrameParams fp;
    fp.mode = m;
    fp.specOcc = specOcc;
    fp.mscMode = mscMode;
    fp.protA = protA;
    fp.protB = protB;
    fp.bytesA = bytesA;

    int nLoss = 0;
    getMscCellCounts(m, specOcc, fp.nMux, nLoss);
    if (fp.nMux <= 20) return fp;

    const auto cfgA = getMscCodeConfig(m, mscMode, protA);
    const auto cfgB = getMscCodeConfig(m, mscMode, protB);

    if (bytesA > 0) {
        // Clause 7.2.1.1 N1 formula (Page 90):
        // N1 = ceil( 8*X / (2 * RY_lcm * sum(R_p)) ) * RY_lcm
        int ryLcm = cfgA.ryLcm;
        int sumNum = 0;
        for (int p = 0; p < cfgA.numLevels; ++p) {
            const auto& pr = getPunctRate(cfgA.rateIdx[p]);
            sumNum += (ryLcm / pr.ry) * pr.rx;
        }
        int denom = 2 * sumNum;
        int mult = (denom > 0) ? ((8 * bytesA + denom - 1) / denom) : 0;
        fp.n1 = std::min(fp.nMux - 20, mult * ryLcm);
    } else {
        fp.n1 = 0;
    }
    fp.n2 = fp.nMux - fp.n1;

    fp.l1 = 0;
    fp.l2 = 0;
    for (int p = 0; p < cfgB.numLevels; ++p) {
        if (fp.n1 > 0) {
            const auto& prA = getPunctRate(cfgA.rateIdx[p]);
            fp.l1 += (2 * fp.n1 / prA.ry) * prA.rx;
        }
        const auto& prB = getPunctRate(cfgB.rateIdx[p]);
        fp.l2 += prB.rx * ((2 * fp.n2 - 12) / prB.ry);
    }
    fp.lMux = fp.l1 + fp.l2;
    return fp;
}

std::vector<std::complex<float>> encodeMscCells(const MscFrameParams& fp,
                                                const std::vector<uint8_t>& mscBits)
{
    if (fp.nMux <= 0 || fp.lMux <= 0) return {};

    const auto cfgA = getMscCodeConfig(fp.mode, fp.mscMode, fp.protA);
    const auto cfgB = getMscCodeConfig(fp.mode, fp.mscMode, fp.protB);
    const int P = cfgB.numLevels;

    int mp1[3] = {0, 0, 0};
    int mp2[3] = {0, 0, 0};
    int rpTail[3] = {0, 0, 0};
    for (int p = 0; p < P; ++p) {
        if (fp.n1 > 0) {
            const auto& prA = getPunctRate(cfgA.rateIdx[p]);
            mp1[p] = (2 * fp.n1 / prA.ry) * prA.rx;
        }
        const auto& prB = getPunctRate(cfgB.rateIdx[p]);
        int blk = (2 * fp.n2 - 12) / prB.ry;
        mp2[p] = prB.rx * blk;
        rpTail[p] = (2 * fp.n2 - 12) - prB.ry * blk;
    }

    std::vector<uint8_t> scram = mscBits;
    scram.resize(static_cast<size_t>(fp.lMux), 0);
    applyEnergyDispersal(scram);

    // Partitioning of bitstream in SM (Clause 7.3.1.1, Page 94):
    // First all Part A bits (p=0..P-1), then all Part B bits (p=0..P-1)
    std::vector<uint8_t> xLevel[3];
    for (int p = 0; p < P; ++p) xLevel[p].reserve(static_cast<size_t>(mp1[p] + mp2[p]));
    int off = 0;
    for (int p = 0; p < P; ++p) {
        xLevel[p].insert(xLevel[p].end(), scram.begin() + off, scram.begin() + off + mp1[p]);
        off += mp1[p];
    }
    for (int p = 0; p < P; ++p) {
        xLevel[p].insert(xLevel[p].end(), scram.begin() + off, scram.begin() + off + mp2[p]);
        off += mp2[p];
    }

    // Encode & bit-interleave each level (Clause 7.3.3.3, Page 104: Part A and Part B interleaved separately!)
    // Note: For 64-QAM level 0 has NO bit interleaver (Figure 20, Page 93: only I1 and I2 exist!)
    // For 16-QAM: I0 (t0=13) and I1 (t1=21) both exist (Figure 23)
    // For 4-QAM: I0 (t0=21) exists (Figure 24)
    std::vector<uint8_t> yLevel[3];
    for (int p = 0; p < P; ++p) {
        auto v = convEncode(xLevel[p], cfgA.rateIdx[p], mp1[p], cfgB.rateIdx[p], true, rpTail[p]);
        v.resize(static_cast<size_t>(2 * fp.nMux), 0);

        bool doInterl = true;
        int t0 = 21;
        if (P == 3) {
            if (p == 0) doInterl = false;
            else if (p == 1) t0 = 13;
            else t0 = 21;
        } else if (P == 2) {
            t0 = (p == 0) ? 13 : 21;
        } else {
            t0 = 21;
        }

        if (!doInterl) {
            yLevel[p] = std::move(v);
        } else {
            yLevel[p].resize(static_cast<size_t>(2 * fp.nMux));
            if (fp.n1 > 0) {
                auto pi1 = buildInterleaverPerm(2 * fp.n1, t0);
                for (int i = 0; i < 2 * fp.n1; ++i) {
                    yLevel[p][static_cast<size_t>(i)] = v[static_cast<size_t>(pi1[static_cast<size_t>(i)])];
                }
            }
            auto pi2 = buildInterleaverPerm(2 * fp.n2, t0);
            int base = 2 * fp.n1;
            for (int i = 0; i < 2 * fp.n2; ++i) {
                yLevel[p][static_cast<size_t>(base + i)] = v[static_cast<size_t>(base + pi2[static_cast<size_t>(i)])];
            }
        }
    }

    // QAM Mapping (Clause 7.4)
    std::vector<std::complex<float>> cells(static_cast<size_t>(fp.nMux));
    if (P == 1) {
        for (int i = 0; i < fp.nMux; ++i) {
            cells[static_cast<size_t>(i)] = {
                map4QamAxis(yLevel[0][static_cast<size_t>(2 * i)]),
                map4QamAxis(yLevel[0][static_cast<size_t>(2 * i + 1)])
            };
        }
    } else if (P == 2) {
        for (int i = 0; i < fp.nMux; ++i) {
            int iIdx = (yLevel[0][static_cast<size_t>(2 * i)] << 1) | yLevel[1][static_cast<size_t>(2 * i)];
            int qIdx = (yLevel[0][static_cast<size_t>(2 * i + 1)] << 1) | yLevel[1][static_cast<size_t>(2 * i + 1)];
            cells[static_cast<size_t>(i)] = { k16Levels[iIdx], k16Levels[qIdx] };
        }
    } else {
        for (int i = 0; i < fp.nMux; ++i) {
            int iIdx = (yLevel[0][static_cast<size_t>(2 * i)] << 2)
                     | (yLevel[1][static_cast<size_t>(2 * i)] << 1)
                     |  yLevel[2][static_cast<size_t>(2 * i)];
            int qIdx = (yLevel[0][static_cast<size_t>(2 * i + 1)] << 2)
                     | (yLevel[1][static_cast<size_t>(2 * i + 1)] << 1)
                     |  yLevel[2][static_cast<size_t>(2 * i + 1)];
            cells[static_cast<size_t>(i)] = { k64Levels[iIdx], k64Levels[qIdx] };
        }
    }
    return cells;
}

std::vector<uint8_t> decodeMscCells(const MscFrameParams& fp,
                                    const std::vector<std::complex<float>>& eqCells,
                                    const std::vector<float>& csiPow,
                                    int msdIterations)
{
    if (fp.nMux <= 0 || fp.lMux <= 0 || static_cast<int>(eqCells.size()) < fp.nMux) return {};

    const auto cfgA = getMscCodeConfig(fp.mode, fp.mscMode, fp.protA);
    const auto cfgB = getMscCodeConfig(fp.mode, fp.mscMode, fp.protB);
    const int P = cfgB.numLevels;
    const int nCells = fp.nMux;

    int mp1[3] = {0, 0, 0};
    int mp2[3] = {0, 0, 0};
    int rpTail[3] = {0, 0, 0};
    for (int p = 0; p < P; ++p) {
        if (fp.n1 > 0) {
            const auto& prA = getPunctRate(cfgA.rateIdx[p]);
            mp1[p] = (2 * fp.n1 / prA.ry) * prA.rx;
        }
        const auto& prB = getPunctRate(cfgB.rateIdx[p]);
        int blk = (2 * fp.n2 - 12) / prB.ry;
        mp2[p] = prB.rx * blk;
        rpTail[p] = (2 * fp.n2 - 12) - prB.ry * blk;
    }

    // Precompute interleaver permutations for each level
    bool doInterl[3] = { true, true, true };
    std::vector<int> pi1[3], pi2[3];
    for (int p = 0; p < P; ++p) {
        int t0 = 21;
        if (P == 3) {
            if (p == 0) doInterl[p] = false;
            else if (p == 1) t0 = 13;
            else t0 = 21;
        } else if (P == 2) {
            t0 = (p == 0) ? 13 : 21;
        } else {
            t0 = 21;
        }
        if (doInterl[p]) {
            if (fp.n1 > 0) pi1[p] = buildInterleaverPerm(2 * fp.n1, t0);
            pi2[p] = buildInterleaverPerm(2 * fp.n2, t0);
        }
    }

    auto deinterlLevel = [&](int p, const std::vector<float>& yLlr) -> std::vector<float> {
        if (!doInterl[p]) return yLlr;
        std::vector<float> v(static_cast<size_t>(2 * nCells), 0.0f);
        if (fp.n1 > 0) {
            for (int i = 0; i < 2 * fp.n1; ++i) {
                v[static_cast<size_t>(pi1[p][static_cast<size_t>(i)])] = yLlr[static_cast<size_t>(i)];
            }
        }
        int base = 2 * fp.n1;
        for (int i = 0; i < 2 * fp.n2; ++i) {
            v[static_cast<size_t>(base + pi2[p][static_cast<size_t>(i)])] = yLlr[static_cast<size_t>(base + i)];
        }
        return v;
    };

    auto interlLevel = [&](int p, const std::vector<uint8_t>& vBits) -> std::vector<uint8_t> {
        if (!doInterl[p]) return vBits;
        std::vector<uint8_t> y(static_cast<size_t>(2 * nCells), 0);
        if (fp.n1 > 0) {
            for (int i = 0; i < 2 * fp.n1; ++i) {
                y[static_cast<size_t>(i)] = vBits[static_cast<size_t>(pi1[p][static_cast<size_t>(i)])];
            }
        }
        int base = 2 * fp.n1;
        for (int i = 0; i < 2 * fp.n2; ++i) {
            y[static_cast<size_t>(base + i)] = vBits[static_cast<size_t>(base + pi2[p][static_cast<size_t>(i)])];
        }
        return y;
    };

    std::vector<uint8_t> decLevel[3];
    std::vector<uint8_t> yHat[3];
    bool levelValid[3] = { false, false, false };

    const int iters = (P == 1) ? 1 : std::max(1, msdIterations);
    for (int iter = 0; iter < iters; ++iter) {
        for (int p = 0; p < P; ++p) {
            std::vector<float> yLlr(static_cast<size_t>(2 * nCells), 0.0f);
            for (int i = 0; i < nCells; ++i) {
                float csi = (i < static_cast<int>(csiPow.size())) ? csiPow[static_cast<size_t>(i)] : 1.0f;
                float re = eqCells[static_cast<size_t>(i)].real();
                float im = eqCells[static_cast<size_t>(i)].imag();
                if (P == 1) {
                    yLlr[static_cast<size_t>(2 * i)]     = 2.0f * kSqrt2 * csi * re;
                    yLlr[static_cast<size_t>(2 * i + 1)] = 2.0f * kSqrt2 * csi * im;
                } else if (P == 2) {
                    int kb0I = (p != 0 && levelValid[0]) ? yHat[0][static_cast<size_t>(2 * i)]     : -1;
                    int kb0Q = (p != 0 && levelValid[0]) ? yHat[0][static_cast<size_t>(2 * i + 1)] : -1;
                    int kb1I = (p != 1 && levelValid[1]) ? yHat[1][static_cast<size_t>(2 * i)]     : -1;
                    int kb1Q = (p != 1 && levelValid[1]) ? yHat[1][static_cast<size_t>(2 * i + 1)] : -1;
                    yLlr[static_cast<size_t>(2 * i)]     = demap16AxisLlr(re, csi, p, kb0I, kb1I);
                    yLlr[static_cast<size_t>(2 * i + 1)] = demap16AxisLlr(im, csi, p, kb0Q, kb1Q);
                } else {
                    int kb0I = (p != 0 && levelValid[0]) ? yHat[0][static_cast<size_t>(2 * i)]     : -1;
                    int kb0Q = (p != 0 && levelValid[0]) ? yHat[0][static_cast<size_t>(2 * i + 1)] : -1;
                    int kb1I = (p != 1 && levelValid[1]) ? yHat[1][static_cast<size_t>(2 * i)]     : -1;
                    int kb1Q = (p != 1 && levelValid[1]) ? yHat[1][static_cast<size_t>(2 * i + 1)] : -1;
                    int kb2I = (p != 2 && levelValid[2]) ? yHat[2][static_cast<size_t>(2 * i)]     : -1;
                    int kb2Q = (p != 2 && levelValid[2]) ? yHat[2][static_cast<size_t>(2 * i + 1)] : -1;
                    yLlr[static_cast<size_t>(2 * i)]     = demap64AxisLlr(re, csi, p, kb0I, kb1I, kb2I);
                    yLlr[static_cast<size_t>(2 * i + 1)] = demap64AxisLlr(im, csi, p, kb0Q, kb1Q, kb2Q);
                }
            }

            auto vLlr = deinterlLevel(p, yLlr);
            std::vector<uint8_t> reenc;
            decLevel[p] = viterbiDecode(
                vLlr, mp1[p] + mp2[p],
                cfgA.rateIdx[p], mp1[p],
                cfgB.rateIdx[p],
                true, rpTail[p],
                (P > 1) ? &reenc : nullptr);

            if (P > 1) {
                reenc.resize(static_cast<size_t>(2 * nCells), 0);
                yHat[p] = interlLevel(p, reenc);
                levelValid[p] = true;
            }
        }
    }

    // Reassemble SM bitstream (Part A across levels, then Part B across levels)
    std::vector<uint8_t> out;
    out.reserve(static_cast<size_t>(fp.lMux));
    for (int p = 0; p < P; ++p) {
        out.insert(out.end(), decLevel[p].begin(), decLevel[p].begin() + mp1[p]);
    }
    for (int p = 0; p < P; ++p) {
        out.insert(out.end(), decLevel[p].begin() + mp1[p], decLevel[p].begin() + mp1[p] + mp2[p]);
    }
    applyEnergyDispersal(out);
    return out;
}

// ============================================================================
// Normative ETSI Clause 7.6 MSC Cell Interleaver / De-interleaver
// z_hat_{n, i} = z_{n - (i mod D), Pi(i)}  with t0 = 5
// ============================================================================

void MscCellDeinterleaver::configure(int nMux, bool longInterleaving, int longDepthD) {
    int newDepth = longInterleaving ? std::max(1, longDepthD) : 1;
    if (nMux == nMux_ && newDepth == depth_) return;
    nMux_ = nMux;
    depth_ = newDepth;
    perm_ = buildInterleaverPerm(nMux_, 5);
    reset();
}

void MscCellDeinterleaver::reset() {
    cellHist_.assign(static_cast<size_t>(depth_), std::vector<std::complex<float>>(static_cast<size_t>(nMux_), {0.0f, 0.0f}));
    csiHist_.assign(static_cast<size_t>(depth_), std::vector<float>(static_cast<size_t>(nMux_), 0.0f));
    framesSeen_ = 0;
}

bool MscCellDeinterleaver::process(
    const std::vector<std::complex<float>>& rxCells,
    const std::vector<float>& rxCsi,
    std::vector<std::complex<float>>& outCells,
    std::vector<float>& outCsi)
{
    if (nMux_ <= 0 || static_cast<int>(rxCells.size()) < nMux_) return false;

    if (depth_ == 1) {
        outCells.resize(static_cast<size_t>(nMux_));
        outCsi.resize(static_cast<size_t>(nMux_));
        for (int i = 0; i < nMux_; ++i) {
            int dst = perm_[static_cast<size_t>(i)];
            outCells[static_cast<size_t>(dst)] = rxCells[static_cast<size_t>(i)];
            outCsi[static_cast<size_t>(dst)]   = (i < static_cast<int>(rxCsi.size())) ? rxCsi[static_cast<size_t>(i)] : 1.0f;
        }
        framesSeen_++;
        return true;
    }

    // Shift history: cellHist_[0] holds frame being completed (oldest), cellHist_[depth_-1] newest
    // When transmitter sends frame n: rx[i] came from tx frame (n - (i % D)) at position perm_[i].
    // Therefore rx[i] belongs to buffer slot (D - 1 - (i % D))!
    // After filling slot (D - 1 - (i % D)), slot 0 has received ALL components from D consecutive rx frames!
    for (int i = 0; i < nMux_; ++i) {
        int slot = depth_ - 1 - (i % depth_);
        int dst = perm_[static_cast<size_t>(i)];
        cellHist_[static_cast<size_t>(slot)][static_cast<size_t>(dst)] = rxCells[static_cast<size_t>(i)];
        csiHist_[static_cast<size_t>(slot)][static_cast<size_t>(dst)]  = (i < static_cast<int>(rxCsi.size())) ? rxCsi[static_cast<size_t>(i)] : 1.0f;
    }

    framesSeen_++;
    bool ready = (framesSeen_ >= depth_);
    if (ready) {
        outCells = cellHist_[0];
        outCsi   = csiHist_[0];
    }

    // Rotate buffers forward (slot 0 popped, new empty slot at depth_-1)
    for (int d = 0; d < depth_ - 1; ++d) {
        cellHist_[static_cast<size_t>(d)].swap(cellHist_[static_cast<size_t>(d + 1)]);
        csiHist_[static_cast<size_t>(d)].swap(csiHist_[static_cast<size_t>(d + 1)]);
    }
    return ready;
}

void MscCellInterleaver::configure(int nMux, bool longInterleaving, int longDepthD) {
    nMux_ = nMux;
    depth_ = longInterleaving ? std::max(1, longDepthD) : 1;
    perm_ = buildInterleaverPerm(nMux_, 5);
    reset();
}

void MscCellInterleaver::reset() {
    hist_.assign(static_cast<size_t>(depth_), std::vector<std::complex<float>>(static_cast<size_t>(nMux_), {0.0f, 0.0f}));
    writeIdx_ = 0;
}

std::vector<std::complex<float>> MscCellInterleaver::process(const std::vector<std::complex<float>>& inCells) {
    std::vector<std::complex<float>> out(static_cast<size_t>(nMux_), {0.0f, 0.0f});
    if (nMux_ <= 0 || static_cast<int>(inCells.size()) < nMux_) return out;

    hist_[static_cast<size_t>(writeIdx_)] = inCells;
    for (int i = 0; i < nMux_; ++i) {
        int lag = i % depth_;
        int srcBuf = (writeIdx_ - lag + depth_) % depth_;
        out[static_cast<size_t>(i)] = hist_[static_cast<size_t>(srcBuf)][static_cast<size_t>(perm_[static_cast<size_t>(i)])];
    }
    writeIdx_ = (writeIdx_ + 1) % depth_;
    return out;
}

} // namespace Drm
} // namespace RTLSDR
