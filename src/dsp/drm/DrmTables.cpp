#include "DrmTables.hpp"

#include <cmath>
#include <stdexcept>

namespace RTLSDR {
namespace Drm {

static constexpr double kTwoPi = 6.28318530717958647692;
static constexpr float kSqrt2 = 1.41421356237309504880f;

static inline std::complex<float> phase1024ToComplex(int p1024, float amp) {
    int p = ((p1024 % 1024) + 1024) % 1024;
    double rad = kTwoPi * static_cast<double>(p) / 1024.0;
    return { amp * static_cast<float>(std::cos(rad)), amp * static_cast<float>(std::sin(rad)) };
}

const ModeParams& getModeParams(Mode m) {
    static const ModeParams kParams[5] = {
        // Mode A: Tu=24ms (1152), Tg=2.67ms (128), Ts=1280, Ns=15, NsSdc=2, M_TF=3
        { Mode::A, 1152, 128, 1280, 15, 2, 3, 5, 4, 5, 2, 36, 65,  72,  48000.0 },
        // Mode B: Tu=21.33ms (1024), Tg=5.33ms (256), Ts=1280, Ns=15, NsSdc=2, M_TF=3
        { Mode::B, 1024, 256, 1280, 15, 2, 3, 5, 2, 3, 1, 12, 65,  72,  48000.0 },
        // Mode C: Tu=14.67ms (704), Tg=5.33ms (256), Ts=960, Ns=20, NsSdc=3, M_TF=3
        { Mode::C,  704, 256,  960, 20, 3, 3, 5, 2, 2, 1, 12, 65,  72,  48000.0 },
        // Mode D: Tu=9.33ms (448), Tg=7.33ms (352), Ts=800, Ns=24, NsSdc=3, M_TF=3
        { Mode::D,  448, 352,  800, 24, 3, 3, 5, 1, 3, 1, 14, 65,  72,  48000.0 },
        // Mode E: Tu=2.25ms (432), Tg=0.25ms (48), Ts=480, Ns=40, NsSdc=5, M_TF=4
        { Mode::E,  432,  48,  480, 40, 5, 4, 6, 4, 4, 2,  0, 244, 116, 192000.0 },
    };
    return kParams[static_cast<int>(m)];
}

bool isValidSpecOcc(Mode m, int specOcc) {
    int kMin = 0, kMax = 0;
    return getCarrierBounds(m, specOcc, kMin, kMax);
}

bool getCarrierBounds(Mode m, int specOcc, int& kMin, int& kMax) {
    if (specOcc < 0 || specOcc > 5) return false;
    // ETSI ES 201 980 Table 49
    static const int kBounds[5][6][2] = {
        // Mode A
        { {2, 102}, {2, 114}, {-102, 102}, {-114, 114}, {-98, 314}, {-110, 350} },
        // Mode B
        { {1,  91}, {1, 103}, { -91,  91}, {-103, 103}, {-87, 279}, { -99, 311} },
        // Mode C (only SO 3 and SO 5)
        { {0,   0}, {0,   0}, {   0,   0}, { -69,  69}, {  0,   0}, { -67, 213} },
        // Mode D (only SO 3 and SO 5)
        { {0,   0}, {0,   0}, {   0,   0}, { -44,  44}, {  0,   0}, { -43, 135} },
        // Mode E (only SO 0)
        { {-106, 106}, {0, 0}, {  0,   0}, {   0,   0}, {  0,   0}, {   0,   0} }
    };
    const int mi = static_cast<int>(m);
    if (kBounds[mi][specOcc][0] == 0 && kBounds[mi][specOcc][1] == 0) return false;
    kMin = kBounds[mi][specOcc][0];
    kMax = kBounds[mi][specOcc][1];
    return true;
}

bool isUnusedCarrier(Mode m, int k) {
    // ETSI ES 201 980 Table 50
    switch (m) {
        case Mode::A: return (k == -1 || k == 0 || k == 1);
        case Mode::B:
        case Mode::C:
        case Mode::D: return (k == 0);
        case Mode::E: return false;
    }
    return false;
}

float specOccToBandwidthKhz(Mode m, int specOcc) {
    if (m == Mode::E) return 96.0f;
    static const float kBw[6] = { 4.5f, 5.0f, 9.0f, 10.0f, 18.0f, 20.0f };
    if (specOcc < 0 || specOcc > 5) return 10.0f;
    return kBw[specOcc];
}

const std::vector<PilotCell>& getFreqPilots(Mode m) {
    // ETSI ES 201 980 Tables 51 & 52
    static const std::vector<PilotCell> kA = { {18, 205}, {54, 836}, {72, 215} };
    static const std::vector<PilotCell> kB = { {16, 331}, {48, 651}, {64, 555} };
    static const std::vector<PilotCell> kC = { {11, 214}, {33, 392}, {44, 242} };
    static const std::vector<PilotCell> kD = { { 7, 788}, {21, 1014}, {28, 332} };
    static const std::vector<PilotCell> kE = {};
    switch (m) {
        case Mode::A: return kA;
        case Mode::B: return kB;
        case Mode::C: return kC;
        case Mode::D: return kD;
        case Mode::E: default: return kE;
    }
}

const std::vector<PilotCell>& getTimePilots(Mode m) {
    // ETSI ES 201 980 Tables 53-57
    static const std::vector<PilotCell> kA = {
        {17, 973}, {18, 205}, {19, 717}, {21, 264}, {28, 357}, {29, 357}, {32, 952},
        {33, 440}, {39, 856}, {40,  88}, {41,  88}, {53,  68}, {54, 836}, {55, 836},
        {56, 836}, {60,1008}, {61,1008}, {63, 752}, {71, 215}, {72, 215}, {73, 727}
    };
    static const std::vector<PilotCell> kB = {
        {14, 304}, {16, 331}, {18, 108}, {20, 620}, {24, 192}, {26, 704}, {32,  44},
        {36, 432}, {42, 588}, {44, 844}, {48, 651}, {49, 651}, {50, 651}, {54, 460},
        {56, 460}, {62, 944}, {64, 555}, {66, 940}, {68, 428}
    };
    static const std::vector<PilotCell> kC = {
        { 8, 722}, {10, 466}, {11, 214}, {12, 214}, {14, 479}, {16, 516}, {18, 260},
        {22, 577}, {24, 662}, {28,   3}, {30, 771}, {32, 392}, {33, 392}, {36,  37},
        {38,  37}, {42, 474}, {44, 242}, {45, 242}, {46, 754}
    };
    static const std::vector<PilotCell> kD = {
        { 5, 636}, { 6, 124}, { 7, 788}, { 8, 788}, { 9, 200}, {11, 688}, {12, 152},
        {14, 920}, {15, 920}, {17, 644}, {18, 388}, {20, 652}, {21,1014}, {23, 176},
        {24, 176}, {26, 752}, {27, 496}, {28, 332}, {29, 432}, {30, 964}, {32, 452}
    };
    static const std::vector<PilotCell> kE = {
        {-80, 219}, {-79, 475}, {-77, 987}, {-53, 652}, {-52, 652}, {-51, 140}, {-32, 819},
        {-31, 819}, { 12, 907}, { 13, 907}, { 14, 651}, { 21, 903}, { 22, 391}, { 23, 903},
        { 40, 203}, { 41, 203}, { 42, 203}, { 67, 797}, { 68,  29}, { 79, 508}, { 80, 508}
    };
    switch (m) {
        case Mode::A: return kA;
        case Mode::B: return kB;
        case Mode::C: return kC;
        case Mode::D: return kD;
        case Mode::E: default: return kE;
    }
}

static bool isBoostedGainPilot(Mode m, int k, int specOcc) {
    // ETSI ES 201 980 Table 59 (amplitude = 2.0, power boost = 4)
    static const int kBoost[5][6][4] = {
        // Mode A
        { {2, 6, 98, 102}, {2, 6, 110, 114}, {-102, -98, 98, 102}, {-114, -110, 110, 114}, {-98, -94, 310, 314}, {-110, -106, 346, 350} },
        // Mode B
        { {1, 3, 89,  91}, {1, 3, 101, 103}, { -91, -89, 89,  91}, {-103, -101, 101, 103}, {-87, -85, 277, 279}, { -99,  -97, 309, 311} },
        // Mode C
        { {0, 0,  0,   0}, {0, 0,   0,   0}, {   0,   0,  0,   0}, { -69,  -67,  67,  69}, {  0,   0,   0,   0}, { -67,  -65, 211, 213} },
        // Mode D
        { {0, 0,  0,   0}, {0, 0,   0,   0}, {   0,   0,  0,   0}, { -44,  -43,  43,  44}, {  0,   0,   0,   0}, { -43,  -42, 134, 135} },
        // Mode E
        { {-106, -102, 102, 106}, {0,0,0,0}, {0,0,0,0}, {0,0,0,0}, {0,0,0,0}, {0,0,0,0} }
    };
    const int mi = static_cast<int>(m);
    if (specOcc < 0 || specOcc > 5) return false;
    for (int i = 0; i < 4; ++i) {
        if (kBoost[mi][specOcc][i] == k && k != 0) return true;
    }
    return false;
}

bool isGainPilot(Mode m, int s, int k, int specOcc) {
    int kMin = 0, kMax = 0;
    if (!getCarrierBounds(m, specOcc, kMin, kMax)) return false;
    if (k < kMin || k > kMax || isUnusedCarrier(m, k)) return false;
    const auto& mp = getModeParams(m);
    int n = s % mp.y;
    int diff = k - mp.k0 - mp.x * n;
    int step = mp.x * mp.y;
    return (diff % step == 0);
}

std::complex<float> getGainPilotValue(Mode m, int s, int k, int specOcc) {
    const auto& mp = getModeParams(m);
    int n = s % mp.y;
    int mIdx = s / mp.y;
    int p = (k - mp.k0 - mp.x * n) / (mp.x * mp.y);
    float amp = isBoostedGainPilot(m, k, specOcc) ? 2.0f : kSqrt2;

    int phi1024 = 0;
    if (m == Mode::A) {
        // ETSI ES 201 980 Clause 8.4.4.3.2
        static const int W[5][3] = {
            {228, 341, 455}, {455, 569, 683}, {683, 796, 910}, {910, 0, 114}, {114, 228, 341}
        };
        static const int Z[5][3] = {
            {0, 81, 248}, {18, 106, 106}, {122, 116, 31}, {129, 129, 39}, {33, 32, 111}
        };
        phi1024 = 4 * Z[n][mIdx] + p * W[n][mIdx] + p * p * (1 + s) * 36;
    } else if (m == Mode::B) {
        // ETSI ES 201 980 Clause 8.4.4.3.3
        static const int W[3][5] = {
            {512, 0, 512, 0, 512},
            {0, 512, 0, 512, 0},
            {512, 0, 512, 0, 512}
        };
        static const int Z[3][5] = {
            {0, 57, 164, 64, 12},
            {168, 255, 161, 106, 118},
            {25, 232, 132, 233, 38}
        };
        phi1024 = 4 * Z[n][mIdx] + p * W[n][mIdx] + p * p * (1 + s) * 12;
    } else if (m == Mode::C) {
        // ETSI ES 201 980 Clause 8.4.4.3.4
        static const int W[2][10] = {
            {465, 372, 279, 186, 93, 0, 931, 838, 745, 652},
            {931, 838, 745, 652, 559, 465, 372, 279, 186, 93}
        };
        static const int Z[2][10] = {
            {0, 76, 29, 76, 9, 190, 161, 248, 33, 108},
            {179, 178, 83, 253, 127, 105, 101, 198, 250, 145}
        };
        phi1024 = 4 * Z[n][mIdx] + p * W[n][mIdx] + p * p * (1 + s) * 12;
    } else if (m == Mode::D) {
        // ETSI ES 201 980 Clause 8.4.4.3.5
        static const int W[3][8] = {
            {366, 439, 512, 585, 658, 731, 805, 878},
            {731, 805, 878, 951, 0, 73, 146, 219},
            {73, 146, 219, 293, 366, 439, 512, 585}
        };
        static const int Z[3][8] = {
            {0, 240, 17, 60, 220, 38, 151, 101},
            {110, 7, 78, 82, 175, 150, 106, 25},
            {165, 7, 252, 124, 253, 177, 197, 142}
        };
        phi1024 = 4 * Z[n][mIdx] + p * W[n][mIdx] + p * p * (1 + s) * 14;
    } else {
        // Mode E: ETSI ES 201 980 Clause 8.4.4.3.6
        static const int R[4][10] = {
            {39, 118, 197, 276, 354, 433, 39, 118, 197, 276},
            {37, 183, 402,  37, 183, 402, 37, 183, 402,  37},
            {110, 329, 475, 110, 329, 475, 110, 329, 475, 110},
            {79, 158, 236, 315, 394, 473, 79, 158, 236, 315}
        };
        static const int Z[4][10] = {
            {473, 394, 315, 236, 158,  79,   0,   0,   0,   0},
            {183, 914, 402,  37, 475, 841, 768, 768, 987, 183},
            {549, 622, 475, 110,  37, 622, 256, 768, 329, 549},
            { 79, 158, 236, 315, 394, 473, 158, 315, 473, 630}
        };
        static const int Q[4][10] = {
            {329,  489, 894, 419, 607, 519, 1020, 942,  817, 939},
            {824, 1023,  74, 319, 225, 207,  348, 422,  395,  92},
            {959,  379,   7, 738, 500, 920,  440, 727,  263, 733},
            {907,  946, 924,  91, 189, 133,  910, 804, 1022, 433}
        };
        phi1024 = p * p * R[n][mIdx] + p * Z[n][mIdx] + Q[n][mIdx];
    }

    return phase1024ToComplex(phi1024, amp);
}

bool getAfsPilotValue(Mode m, int frameInSuperframe, int s, int k, std::complex<float>& outVal) {
    if (m != Mode::E) return false;
    bool isS4  = (frameInSuperframe == 0 && s == 4);
    bool isS39 = (frameInSuperframe == 3 && s == 39);
    if (!isS4 && !isS39) return false;
    if (k < -106 || k > 106 || ((k + 106) % 4) != 0) return false;

    // ETSI ES 201 980 Table 61 (54 entries for k = -106, -102, ..., +106)
    static const int kPhS4[54] = {
        134, 866, 588, 325,  77, 868, 649, 445, 256,  82, 946, 801, 671, 556,
        455, 369, 298, 242, 200, 173, 161, 164, 181, 213, 260, 322, 398, 489,
        595, 716, 851,1001, 142, 322, 516, 725, 949, 164, 417, 685, 968, 242,
        554, 881, 199, 556, 927, 289, 690,  82, 512, 957, 393, 868
    };
    static const int kPhS39[54] = {
        115, 135, 194, 293, 431, 608, 825,  57, 353, 688,  38, 452, 905, 373,
        905, 452,  39, 689, 354,  59, 827, 610, 433, 295, 197, 138, 118, 138,
        197, 295, 433, 610, 827,  59, 354, 689,  39, 452, 905, 373, 905, 452,
         38, 688, 353,  57, 825, 608, 431, 293, 194, 135, 115, 134
    };
    int idx = (k + 106) / 4;
    outVal = phase1024ToComplex(isS4 ? kPhS4[idx] : kPhS39[idx], 1.0f);
    return true;
}

const std::vector<CellCoord>& getFacCells(Mode m) {
    // ETSI ES 201 980 Tables 62-66
    static const std::vector<CellCoord> kFacA = {
        {2,26},{2,46},{2,66},{2,86},
        {3,10},{3,30},{3,50},{3,70},{3,90},
        {4,14},{4,22},{4,34},{4,62},{4,74},{4,94},
        {5,26},{5,38},{5,58},{5,66},{5,78},
        {6,22},{6,30},{6,42},{6,62},{6,70},{6,82},
        {7,26},{7,34},{7,46},{7,66},{7,74},{7,86},
        {8,10},{8,30},{8,38},{8,50},{8,58},{8,70},{8,78},{8,90},
        {9,14},{9,22},{9,34},{9,42},{9,62},{9,74},{9,82},{9,94},
        {10,26},{10,38},{10,46},{10,66},{10,86},
        {11,10},{11,30},{11,50},{11,70},{11,90},
        {12,14},{12,34},{12,74},{12,94},
        {13,38},{13,58},{13,78}
    };
    static const std::vector<CellCoord> kFacB = {
        {2,13},{2,25},{2,43},{2,55},{2,67},
        {3,15},{3,27},{3,45},{3,57},{3,69},
        {4,17},{4,29},{4,47},{4,59},{4,71},
        {5,19},{5,31},{5,49},{5,61},{5,73},
        {6,9},{6,21},{6,33},{6,51},{6,63},{6,75},
        {7,11},{7,23},{7,35},{7,53},{7,65},{7,77},
        {8,13},{8,25},{8,37},{8,55},{8,67},{8,79},
        {9,15},{9,27},{9,39},{9,57},{9,69},{9,81},
        {10,17},{10,29},{10,41},{10,59},{10,71},{10,83},
        {11,19},{11,31},{11,43},{11,61},{11,73},
        {12,21},{12,33},{12,45},{12,63},{12,75},
        {13,23},{13,35},{13,47},{13,65},{13,77}
    };
    static const std::vector<CellCoord> kFacC = {
        {3,9},{3,21},{3,45},{3,57},
        {4,23},{4,35},{4,47},
        {5,13},{5,25},{5,37},{5,49},
        {6,15},{6,27},{6,39},{6,51},
        {7,5},{7,17},{7,29},{7,41},{7,53},
        {8,7},{8,19},{8,31},{8,43},{8,55},
        {9,9},{9,21},{9,45},{9,57},
        {10,23},{10,35},{10,47},
        {11,13},{11,25},{11,37},{11,49},
        {12,15},{12,27},{12,39},{12,51},
        {13,5},{13,17},{13,29},{13,41},{13,53},
        {14,7},{14,19},{14,31},{14,43},{14,55},
        {15,9},{15,21},{15,45},{15,57},
        {16,23},{16,35},{16,47},
        {17,13},{17,25},{17,37},{17,49},
        {18,15},{18,27},{18,39},{18,51}
    };
    static const std::vector<CellCoord> kFacD = {
        {3,9},{3,18},{3,27},
        {4,10},{4,19},
        {5,11},{5,20},{5,29},
        {6,12},{6,30},
        {7,13},{7,22},{7,31},
        {8,5},{8,14},{8,23},{8,32},
        {9,6},{9,15},{9,24},{9,33},
        {10,16},{10,25},{10,34},
        {11,8},{11,17},{11,26},{11,35},
        {12,9},{12,18},{12,27},{12,36},
        {13,10},{13,19},{13,37},
        {14,11},{14,20},{14,29},
        {15,12},{15,30},
        {16,13},{16,22},{16,31},
        {17,5},{17,14},{17,23},{17,32},
        {18,6},{18,15},{18,24},{18,33},
        {19,16},{19,25},{19,34},
        {20,8},{20,17},{20,26},{20,35},
        {21,9},{21,18},{21,27},{21,36},
        {22,10},{22,19},{22,37}
    };
    static const std::vector<CellCoord> kFacE = []() {
        std::vector<CellCoord> v;
        v.reserve(244);
        for (int s = 5; s <= 25; ++s) {
            int rem = (s - 5) % 4;
            if (rem == 0) {
                for (int k = -78; k <= 82; k += 16) v.push_back({s, k});
            } else if (rem == 1) {
                for (int k = -90; k <= 86; k += 16) v.push_back({s, k});
            } else if (rem == 2) {
                for (int k = -86; k <= 90; k += 16) v.push_back({s, k});
            } else {
                for (int k = -82; k <= 78; k += 16) v.push_back({s, k});
            }
        }
        v.push_back({26, -90});
        v.push_back({26, -74});
        v.push_back({26, -58});
        return v;
    }();

    switch (m) {
        case Mode::A: return kFacA;
        case Mode::B: return kFacB;
        case Mode::C: return kFacC;
        case Mode::D: return kFacD;
        case Mode::E: default: return kFacE;
    }
}

int getSdcDataBytes(Mode m, int specOcc, int sdcMode) {
    // ETSI ES 201 980 Table 21
    static const int kBytes[5][2][6] = {
        { {37, 43, 85, 97, 184, 207}, {17, 20, 41, 47, 91, 102} }, // A
        { {28, 33, 66, 76, 143, 161}, {13, 15, 32, 37, 70,  79} }, // B
        { { 0,  0,  0, 68,   0, 147}, { 0,  0,  0, 32,  0,  72} }, // C
        { { 0,  0,  0, 33,   0,  78}, { 0,  0,  0, 15,  0,  38} }, // D
        { {113, 0,  0,  0,   0,   0}, {55,  0,  0,  0,  0,   0} }  // E
    };
    if (specOcc < 0 || specOcc > 5 || sdcMode < 0 || sdcMode > 1) return 0;
    return kBytes[static_cast<int>(m)][sdcMode][specOcc];
}

int getSdcCellCount(Mode m, int specOcc) {
    // ETSI ES 201 980 Table 25
    static const int kCells[5][6] = {
        {167, 190, 359, 405, 754, 846}, // A
        {130, 150, 282, 322, 588, 662}, // B
        {  0,   0,   0, 288,   0, 607}, // C
        {  0,   0,   0, 152,   0, 332}, // D
        {936,   0,   0,   0,   0,   0}  // E
    };
    if (specOcc < 0 || specOcc > 5) return 0;
    return kCells[static_cast<int>(m)][specOcc];
}

void getMscCellCounts(Mode m, int specOcc, int& nMux, int& nLoss) {
    // ETSI ES 201 980 Tables 41-45
    static const int kMux[5][6] = {
        {1259, 1422, 2632, 2959, 5464, 6118}, // A
        { 966, 1110, 2051, 2337, 4249, 4774}, // B
        {   0,    0,    0, 1844,    0, 3867}, // C
        {   0,    0,    0, 1226,    0, 2606}, // D
        {7460,    0,    0,    0,    0,    0}  // E
    };
    static const int kLoss[5][6] = {
        {1, 2, 1, 0, 2, 0}, // A
        {2, 0, 0, 2, 0, 1}, // B
        {0, 0, 0, 0, 0, 2}, // C
        {0, 0, 0, 1, 0, 1}, // D
        {2, 0, 0, 0, 0, 0}  // E
    };
    if (specOcc < 0 || specOcc > 5) { nMux = 0; nLoss = 0; return; }
    nMux  = kMux[static_cast<int>(m)][specOcc];
    nLoss = kLoss[static_cast<int>(m)][specOcc];
}

FrameCellMap buildFrameCellMap(Mode m, int specOcc, int frameIdx) {
    FrameCellMap fm;
    fm.mode = m;
    fm.specOcc = specOcc;
    fm.frameIdx = frameIdx;

    const auto& mp = getModeParams(m);
    if (!getCarrierBounds(m, specOcc, fm.kMin, fm.kMax)) {
        // Fallback to standard occupancy
        specOcc = (m == Mode::E) ? 0 : 3;
        fm.specOcc = specOcc;
        getCarrierBounds(m, specOcc, fm.kMin, fm.kMax);
    }
    fm.numCarriers = fm.kMax - fm.kMin + 1;
    fm.ns = mp.ns;
    fm.grid.assign(static_cast<size_t>(fm.ns * fm.numCarriers), CellInfo{});

    // 1. Mark all valid carriers initially as MSC, unused as Unused
    for (int s = 0; s < fm.ns; ++s) {
        for (int k = fm.kMin; k <= fm.kMax; ++k) {
            auto& ci = fm.at(s, k);
            if (isUnusedCarrier(m, k)) {
                ci.type = CellType::Unused;
            } else {
                ci.type = CellType::Msc;
            }
        }
    }

    // 2. Gain reference cells (ETSI Clause 8.4.4)
    for (int s = 0; s < fm.ns; ++s) {
        for (int k = fm.kMin; k <= fm.kMax; ++k) {
            if (isGainPilot(m, s, k, specOcc)) {
                auto& ci = fm.at(s, k);
                ci.type = CellType::GainPilot;
                ci.pilotVal = getGainPilotValue(m, s, k, specOcc);
                ci.boost = std::abs(ci.pilotVal);
            }
        }
    }

    // 3. Mode E AFS reference cells (ETSI Clause 8.4.5, Table 61)
    // Note: where AFS coincides with Gain reference, Gain reference amplitude takes precedence
    if (m == Mode::E) {
        for (int s = 0; s < fm.ns; ++s) {
            for (int k = fm.kMin; k <= fm.kMax; ++k) {
                std::complex<float> afsVal;
                if (getAfsPilotValue(m, frameIdx, s, k, afsVal)) {
                    auto& ci = fm.at(s, k);
                    if (ci.type != CellType::GainPilot) {
                        ci.type = CellType::AfsPilot;
                        ci.pilotVal = afsVal;
                        ci.boost = 1.0f;
                    }
                }
            }
        }
    }

    // 4. Time reference cells (ETSI Clause 8.4.3 — symbol s=0, phase takes precedence over gain ref)
    for (const auto& tp : getTimePilots(m)) {
        if (tp.k >= fm.kMin && tp.k <= fm.kMax && !isUnusedCarrier(m, tp.k)) {
            auto& ci = fm.at(0, tp.k);
            ci.type = CellType::TimePilot;
            ci.pilotVal = phase1024ToComplex(tp.phase1024, kSqrt2);
            ci.boost = kSqrt2;
        }
    }

    // 5. Frequency reference cells (ETSI Clause 8.4.2 — all symbols, phase takes precedence)
    for (const auto& fp : getFreqPilots(m)) {
        if (fp.k >= fm.kMin && fp.k <= fm.kMax && !isUnusedCarrier(m, fp.k)) {
            for (int s = 0; s < fm.ns; ++s) {
                int ph = fp.phase1024;
                // Mode D carriers 7 and 21 invert phase (+512) on odd symbols (Clause 8.4.2.2)
                if (m == Mode::D && (fp.k == 7 || fp.k == 21) && (s & 1)) {
                    ph = (ph + 512) % 1024;
                }
                auto& ci = fm.at(s, fp.k);
                ci.type = CellType::FreqPilot;
                ci.pilotVal = phase1024ToComplex(ph, kSqrt2);
                ci.boost = kSqrt2;
            }
        }
    }

    // 6. FAC cells (ETSI Clause 8.5.2, Tables 62-66)
    const auto& facList = getFacCells(m);
    fm.facCells.reserve(facList.size());
    for (const auto& c : facList) {
        if (c.s >= 0 && c.s < fm.ns && c.k >= fm.kMin && c.k <= fm.kMax) {
            fm.at(c.s, c.k).type = CellType::Fac;
            fm.facCells.push_back(c);
        }
    }

    // 7. SDC cells (frameIdx == 0, symbols 0 .. nsSdc-1, all non-pilot/non-unused cells)
    if (frameIdx == 0) {
        for (int s = 0; s < mp.nsSdc; ++s) {
            for (int k = fm.kMin; k <= fm.kMax; ++k) {
                auto& ci = fm.at(s, k);
                if (ci.type == CellType::Msc) {
                    ci.type = CellType::Sdc;
                    fm.sdcCells.push_back({s, k});
                }
            }
        }
    }

    // 8. Collect ordered MSC cells (increasing k, then increasing s)
    for (int s = 0; s < fm.ns; ++s) {
        for (int k = fm.kMin; k <= fm.kMax; ++k) {
            if (fm.at(s, k).type == CellType::Msc) {
                fm.mscCells.push_back({s, k});
            }
        }
    }

    return fm;
}

const PunctRate& getPunctRate(int rateId) {
    // ETSI ES 201 980 Table 27
    // Bit j of rowMask[r] corresponds to column j (0 .. rx-1)
    static const PunctRate kRates[15] = {
        // 0: 1/6
        { 1,  6, { 0x01, 0x01, 0x01, 0x01, 0x01, 0x01 } },
        // 1: 1/4
        { 1,  4, { 0x01, 0x01, 0x01, 0x01, 0x00, 0x00 } },
        // 2: 3/10 (B0:111, B1:111, B2:111, B3:100)
        { 3, 10, { 0x07, 0x07, 0x07, 0x01, 0x00, 0x00 } },
        // 3: 1/3
        { 1,  3, { 0x01, 0x01, 0x01, 0x00, 0x00, 0x00 } },
        // 4: 4/11 (B0:1111, B1:1111, B2:1110)
        { 4, 11, { 0x0F, 0x0F, 0x07, 0x00, 0x00, 0x00 } },
        // 5: 2/5 (B0:11, B1:11, B2:10)
        { 2,  5, { 0x03, 0x03, 0x01, 0x00, 0x00, 0x00 } },
        // 6: 1/2 (B0:1, B1:1)
        { 1,  2, { 0x01, 0x01, 0x00, 0x00, 0x00, 0x00 } },
        // 7: 4/7 (B0:1111, B1:1010, B2:0100 -> col0:B0,B1; col1:B0,B2; col2:B0,B1; col3:B0)
        { 4,  7, { 0x0F, 0x05, 0x02, 0x00, 0x00, 0x00 } },
        // 8: 3/5 (B0:111, B1:101 -> col0:B0,B1; col1:B0; col2:B0,B1)
        { 3,  5, { 0x07, 0x05, 0x00, 0x00, 0x00, 0x00 } },
        // 9: 2/3 (B0:11, B1:10)
        { 2,  3, { 0x03, 0x01, 0x00, 0x00, 0x00, 0x00 } },
        // 10: 8/11 (B0:11111111, B1:10010010 -> cols 0, 3, 6)
        { 8, 11, { 0xFF, 0x49, 0x00, 0x00, 0x00, 0x00 } },
        // 11: 3/4 (B0:111, B1:100)
        { 3,  4, { 0x07, 0x01, 0x00, 0x00, 0x00, 0x00 } },
        // 12: 4/5 (B0:1111, B1:1000)
        { 4,  5, { 0x0F, 0x01, 0x00, 0x00, 0x00, 0x00 } },
        // 13: 7/8 (B0:1111111, B1:1000000)
        { 7,  8, { 0x7F, 0x01, 0x00, 0x00, 0x00, 0x00 } },
        // 14: 8/9 (B0:11111111, B1:10000000)
        { 8,  9, { 0xFF, 0x01, 0x00, 0x00, 0x00, 0x00 } },
    };
    if (rateId < 0 || rateId >= 15) return kRates[PR_1_2];
    return kRates[rateId];
}

const uint8_t* getTailPunctMask(int rp) {
    // ETSI ES 201 980 Table 28 (rp = 0..11, 6 rows, bits 0..5 = tail step 0..5)
    static const uint8_t kTail[12][6] = {
        { 0x3F, 0x3F, 0x00, 0x00, 0x00, 0x00 }, // rp=0  (12 bits)
        { 0x3F, 0x3F, 0x01, 0x00, 0x00, 0x00 }, // rp=1  (13 bits: B2=100000)
        { 0x3F, 0x3F, 0x09, 0x00, 0x00, 0x00 }, // rp=2  (14 bits: B2=100100)
        { 0x3F, 0x3F, 0x0B, 0x00, 0x00, 0x00 }, // rp=3  (15 bits: B2=110100)
        { 0x3F, 0x3F, 0x1B, 0x00, 0x00, 0x00 }, // rp=4  (16 bits: B2=110110)
        { 0x3F, 0x3F, 0x1F, 0x00, 0x00, 0x00 }, // rp=5  (17 bits: B2=111110)
        { 0x3F, 0x3F, 0x3F, 0x00, 0x00, 0x00 }, // rp=6  (18 bits: B2=111111)
        { 0x3F, 0x3F, 0x3F, 0x01, 0x00, 0x00 }, // rp=7  (19 bits: B3=100000)
        { 0x3F, 0x3F, 0x3F, 0x09, 0x00, 0x00 }, // rp=8  (20 bits: B3=100100)
        { 0x3F, 0x3F, 0x3F, 0x0B, 0x00, 0x00 }, // rp=9  (21 bits: B3=110100)
        { 0x3F, 0x3F, 0x3F, 0x2B, 0x00, 0x00 }, // rp=10 (22 bits: B3=110101)
        { 0x3F, 0x3F, 0x3F, 0x2F, 0x00, 0x00 }, // rp=11 (23 bits: B3=111101)
    };
    if (rp < 0) rp = 0;
    if (rp > 11) rp = 11;
    return kTail[rp];
}

MscCodeConfig getMscCodeConfig(Mode m, int mscMode, int protLevel) {
    if (protLevel < 0) protLevel = 0;
    if (m == Mode::E) {
        if (mscMode == 3) {
            // Table 29: Mode E 4-QAM
            static const MscCodeConfig kE4[4] = {
                { 1, {PR_1_4, 0, 0}, 4 },
                { 1, {PR_1_3, 0, 0}, 3 },
                { 1, {PR_2_5, 0, 0}, 5 },
                { 1, {PR_1_2, 0, 0}, 2 }
            };
            return kE4[protLevel & 3];
        } else {
            // Table 31: Mode E 16-QAM
            static const MscCodeConfig kE16[4] = {
                { 2, {PR_1_6, PR_1_2, 0},  6 },
                { 2, {PR_1_4, PR_4_7, 0}, 28 },
                { 2, {PR_1_3, PR_2_3, 0},  3 },
                { 2, {PR_1_2, PR_3_4, 0},  4 }
            };
            return kE16[protLevel & 3];
        }
    }

    // Modes A, B, C, D
    if (mscMode == 3) {
        // Table 30: 16-QAM SM
        static const MscCodeConfig k16[2] = {
            { 2, {PR_1_3, PR_2_3, 0}, 3 },
            { 2, {PR_1_2, PR_3_4, 0}, 4 }
        };
        return k16[protLevel & 1];
    } else {
        // Table 32: 64-QAM SM
        static const MscCodeConfig k64[4] = {
            { 3, {PR_1_4, PR_1_2, PR_3_4},  4 },
            { 3, {PR_1_3, PR_2_3, PR_4_5}, 15 },
            { 3, {PR_1_2, PR_3_4, PR_7_8},  8 },
            { 3, {PR_2_3, PR_4_5, PR_8_9}, 45 }
        };
        return k64[protLevel & 3];
    }
}

const char* getLanguageName(int langCode) {
    static const char* kLang[16] = {
        "Unspecified", "Arabic", "Bengali", "Chinese",
        "Dutch", "English", "French", "German",
        "Hindi", "Japanese", "Javanese", "Korean",
        "Portuguese", "Russian", "Spanish", "Other"
    };
    return kLang[langCode & 0x0F];
}

const char* getProgramTypeName(int ptyCode) {
    static const char* kPty[32] = {
        "None", "News", "Current Affairs", "Information",
        "Sport", "Education", "Drama", "Culture",
        "Science", "Varied", "Pop Music", "Rock Music",
        "Easy Listening", "Light Classical", "Serious Classical", "Other Music",
        "Weather", "Finance/Business", "Children", "Social Affairs",
        "Religion", "Phone In", "Travel", "Leisure",
        "Jazz Music", "Country Music", "National Music", "Oldies Music",
        "Folk Music", "Documentary", "Not used", "Test/Skip"
    };
    return kPty[ptyCode & 0x1F];
}

} // namespace Drm
} // namespace RTLSDR
