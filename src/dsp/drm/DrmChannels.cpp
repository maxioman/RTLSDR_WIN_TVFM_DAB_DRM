#include "DrmChannels.hpp"
#include "DrmFec.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

#ifdef HAVE_FDK_AAC
#include <aacdecoder_lib.h>
#include <aacenc_lib.h>
#endif

namespace RTLSDR {
namespace Drm {

namespace {

class BitReader {
public:
    BitReader(const uint8_t* bits, size_t len) : bits_(bits), len_(len), pos_(0) {}
    size_t remaining() const { return (pos_ < len_) ? (len_ - pos_) : 0; }
    size_t pos() const { return pos_; }
    uint32_t read(int n) {
        uint32_t v = 0;
        for (int i = 0; i < n; ++i) {
            v <<= 1;
            if (pos_ < len_) v |= (bits_[pos_++] & 1u);
        }
        return v;
    }
    void skip(size_t n) { pos_ = std::min(len_, pos_ + n); }

private:
    const uint8_t* bits_;
    size_t len_;
    size_t pos_;
};

class BitWriter {
public:
    void write(uint32_t val, int n) {
        for (int i = n - 1; i >= 0; --i) {
            bits_.push_back(static_cast<uint8_t>((val >> i) & 1u));
        }
    }
    void writeByte(uint8_t b) { write(b, 8); }
    const std::vector<uint8_t>& bits() const { return bits_; }
    std::vector<uint8_t>& bits() { return bits_; }
    size_t size() const { return bits_.size(); }

private:
    std::vector<uint8_t> bits_;
};

static void decodeNumServices(int code, int& nAudio, int& nData) {
    // ETSI ES 201 980 Clause 6.3.3 (Page 50)
    static const int kTab[16][2] = {
        {4, 0}, {0, 1}, {0, 2}, {0, 3},
        {1, 0}, {1, 1}, {1, 2}, {1, 3},
        {2, 0}, {2, 1}, {2, 2}, {0, 0},
        {3, 0}, {3, 1}, {0, 0}, {0, 4}
    };
    nAudio = kTab[code & 0x0F][0];
    nData  = kTab[code & 0x0F][1];
}

static int encodeNumServices(int nAudio, int nData) {
    for (int c = 0; c < 16; ++c) {
        int a = 0, d = 0;
        decodeNumServices(c, a, d);
        if (a == nAudio && d == nData && (a + d > 0)) return c;
    }
    return 4; // 1 audio service
}

static void mjdToYmd(int mjd, int& y, int& m, int& d) {
    // Standard ETSI EN 300 468 / ES 201 980 MJD conversion
    int yp = static_cast<int>((mjd - 15078.2) / 365.25);
    int mp = static_cast<int>((mjd - 14956.1 - static_cast<int>(yp * 365.25)) / 30.6001);
    d = mjd - 14956 - static_cast<int>(yp * 365.25) - static_cast<int>(mp * 30.6001);
    int k = (mp == 14 || mp == 15) ? 1 : 0;
    y = 1900 + yp + k;
    m = mp - 1 - k * 12;
}

static int drmSampleRateHz(int audioCoding, int srIdx) {
    if (audioCoding == 3) {
        static const int kXhe[8] = { 9600, 12000, 16000, 19200, 24000, 32000, 38400, 48000 };
        return kXhe[srIdx & 7];
    } else {
        switch (srIdx & 7) {
            case 0: return 8000;
            case 1: return 12000;
            case 2: return 16000;
            case 3: return 24000;
            case 5: return 48000;
            default: return 24000;
        }
    }
}

} // anonymous namespace

// ============================================================================
// FAC Parser & Builder (ETSI ES 201 980 Clause 6.3)
// ============================================================================

bool parseFacBits(Mode m, const std::vector<uint8_t>& bits, FacData& out) {
    const auto& mp = getModeParams(m);
    if (static_cast<int>(bits.size()) < mp.facBits) return false;

    const bool isModeE = (m == Mode::E);
    const int payloadBits = isModeE ? 108 : 64;

    // Verify CRC-8 (Clause 6.3.5, Page 52)
    uint8_t expectedCrc = 0;
    if (!isModeE) {
        expectedCrc = calcCrc8(bits.data(), 64);
    } else {
        // Mode E: 108 bits + 4 zero bits = 112 bits for CRC calculation
        std::vector<uint8_t> crcIn(bits.begin(), bits.begin() + 108);
        crcIn.insert(crcIn.end(), 4, 0);
        expectedCrc = calcCrc8(crcIn.data(), 112);
    }

    uint8_t rxCrc = 0;
    for (int i = 0; i < 8; ++i) {
        rxCrc = static_cast<uint8_t>((rxCrc << 1) | (bits[static_cast<size_t>(payloadBits + i)] & 1u));
    }

    out = FacData{};
    out.crcOk = (rxCrc == expectedCrc);
    if (!out.crcOk) return false;

    BitReader br(bits.data(), static_cast<size_t>(payloadBits));
    // Channel parameters (20 bits)
    out.enhancementLayer = (br.read(1) != 0);
    out.identity         = static_cast<int>(br.read(2));
    out.rmFlag           = (br.read(1) != 0);
    out.specOcc          = static_cast<int>(br.read(3));
    out.shortInterleaver = (br.read(1) != 0);
    out.mscMode          = static_cast<int>(br.read(2));
    out.sdcMode          = static_cast<int>(br.read(1));
    int numSrvCode       = static_cast<int>(br.read(4));
    decodeNumServices(numSrvCode, out.numAudioServices, out.numDataServices);
    out.reconfigIndex    = static_cast<int>(br.read(3));
    out.toggleFlag       = (br.read(1) != 0);
    int rfu              = static_cast<int>(br.read(1));

    // Sanity check RFU == 0 and valid spectrum occupancy to reject false CRC matches
    if (rfu != 0) {
        out.crcOk = false;
        return false;
    }
    if (out.rmFlag != isModeE || !isValidSpecOcc(m, out.specOcc)) {
        out.crcOk = false;
        return false;
    }

    // Service parameters (1 set = 44 bits for A-D; 2 sets = 88 bits for E)
    out.numServicesInFac = isModeE ? 2 : 1;
    for (int s = 0; s < out.numServicesInFac; ++s) {
        auto& sv = out.service[s];
        sv.valid      = true;
        sv.serviceId  = br.read(24);
        sv.shortId    = static_cast<int>(br.read(2));
        sv.audioCa    = (br.read(1) != 0);
        sv.language   = static_cast<int>(br.read(4));
        sv.isData     = (br.read(1) != 0);
        sv.descriptor = static_cast<int>(br.read(5));
        sv.dataCa     = (br.read(1) != 0);
        br.skip(6); // rfa
    }

    return true;
}

std::vector<uint8_t> buildFacBits(Mode m, const FacData& fac) {
    const bool isModeE = (m == Mode::E);
    BitWriter bw;

    // 20-bit Channel Parameters
    bw.write(fac.enhancementLayer ? 1u : 0u, 1);
    bw.write(static_cast<uint32_t>(fac.identity & 3), 2);
    bw.write(isModeE ? 1u : 0u, 1);
    bw.write(static_cast<uint32_t>(fac.specOcc & 7), 3);
    bw.write(fac.shortInterleaver ? 1u : 0u, 1);
    bw.write(static_cast<uint32_t>(fac.mscMode & 3), 2);
    bw.write(static_cast<uint32_t>(fac.sdcMode & 1), 1);
    bw.write(static_cast<uint32_t>(encodeNumServices(fac.numAudioServices, fac.numDataServices)), 4);
    bw.write(static_cast<uint32_t>(fac.reconfigIndex & 7), 3);
    bw.write(fac.toggleFlag ? 1u : 0u, 1);
    bw.write(0u, 1); // rfu

    int nSets = isModeE ? 2 : 1;
    for (int s = 0; s < nSets; ++s) {
        const auto& sv = (s < fac.numServicesInFac && fac.service[s].valid) ? fac.service[s] : fac.service[0];
        bw.write(sv.serviceId & 0xFFFFFFu, 24);
        bw.write(static_cast<uint32_t>(sv.shortId & 3), 2);
        bw.write(sv.audioCa ? 1u : 0u, 1);
        bw.write(static_cast<uint32_t>(sv.language & 0xF), 4);
        bw.write(sv.isData ? 1u : 0u, 1);
        bw.write(static_cast<uint32_t>(sv.descriptor & 0x1F), 5);
        bw.write(sv.dataCa ? 1u : 0u, 1);
        bw.write(0u, 6); // rfa
    }

    uint8_t crc = 0;
    if (!isModeE) {
        crc = calcCrc8(bw.bits().data(), 64);
    } else {
        auto tmp = bw.bits();
        tmp.insert(tmp.end(), 4, 0);
        crc = calcCrc8(tmp.data(), 112);
    }
    bw.write(crc, 8);
    return bw.bits();
}

// ============================================================================
// SDC Parser & Builder (ETSI ES 201 980 Clause 6.4)
// ============================================================================

bool parseSdcBits(Mode m, int specOcc, int sdcMode, const std::vector<uint8_t>& bits, SdcData& out) {
    const int nDataBytes = getSdcDataBytes(m, specOcc, sdcMode);
    if (nDataBytes <= 0) return false;
    const size_t minBits = static_cast<size_t>(4 + nDataBytes * 8 + 16);
    if (bits.size() < minBits) return false;

    // Clause 6.4.2 (Page 54): CRC-16 over {0000 | afs_index(4), data_field[nDataBytes]}
    std::vector<uint8_t> crcInput;
    crcInput.reserve(static_cast<size_t>(8 + nDataBytes * 8));
    crcInput.insert(crcInput.end(), 4, 0);
    crcInput.insert(crcInput.end(), bits.begin(), bits.begin() + 4 + nDataBytes * 8);
    uint16_t expectedCrc = calcCrc16(crcInput.data(), crcInput.size());

    uint16_t rxCrc = 0;
    size_t crcStart = static_cast<size_t>(4 + nDataBytes * 8);
    for (int i = 0; i < 16; ++i) {
        rxCrc = static_cast<uint16_t>((rxCrc << 1) | (bits[crcStart + static_cast<size_t>(i)] & 1u));
    }

    out = SdcData{};
    out.crcOk = (rxCrc == expectedCrc);
    if (!out.crcOk) return false;

    BitReader br(bits.data(), crcStart);
    out.afsIndex = static_cast<int>(br.read(4));

    // Parse data entities (Clause 6.4.3.0, Page 54)
    // Header: 7-bit length of body (in whole bytes, excluding initial 4 bits), 1-bit version, 4-bit type
    while (br.remaining() >= 16) {
        int bodyLenBytes = static_cast<int>(br.read(7));
        int versionFlag  = static_cast<int>(br.read(1));
        int entityType   = static_cast<int>(br.read(4));

        // 0x00 padding marks end of entities (Clause 6.4.3.0 Page 55)
        if (bodyLenBytes == 0 && versionFlag == 0 && entityType == 0) {
            break;
        }

        size_t bodyBitsTotal = static_cast<size_t>(4 + bodyLenBytes * 8);
        if (br.remaining() < bodyBitsTotal) break;

        size_t entityStartPos = br.pos();

        if (entityType == 0 && versionFlag == 0) {
            // Type 0: Multiplex Description (Clause 6.4.3.1)
            out.hasMuxDesc = true;
            out.protLevelA = static_cast<int>(br.read(2));
            out.protLevelB = static_cast<int>(br.read(2));
            int nStreams = std::min(4, bodyLenBytes / 3);
            out.numStreams = nStreams;
            for (int st = 0; st < nStreams; ++st) {
                out.streams[st].bytesPartA = static_cast<int>(br.read(12));
                out.streams[st].bytesPartB = static_cast<int>(br.read(12));
            }
        } else if (entityType == 1) {
            // Type 1: Label Data Entity (Clause 6.4.3.2)
            int shortId = static_cast<int>(br.read(2));
            br.skip(2); // rfu
            std::string lbl;
            lbl.reserve(static_cast<size_t>(bodyLenBytes));
            for (int b = 0; b < bodyLenBytes; ++b) {
                char ch = static_cast<char>(br.read(8));
                if (ch != '\0') lbl.push_back(ch);
            }
            if (shortId >= 0 && shortId < 4) {
                out.services[shortId].hasLabel = true;
                out.services[shortId].label = lbl;
            }
        } else if (entityType == 8 && bodyLenBytes >= 3) {
            // Type 8: Time and Date (Clause 6.4.3.9)
            int mjd = static_cast<int>(br.read(17));
            int hr  = static_cast<int>(br.read(5));
            int mn  = static_cast<int>(br.read(6));
            out.hasTime = true;
            mjdToYmd(mjd, out.year, out.month, out.day);
            out.hour = hr;
            out.minute = mn;
            char tbuf[32];
            std::snprintf(tbuf, sizeof(tbuf), "%04d-%02d-%02d %02d:%02d UTC",
                          out.year, out.month, out.day, out.hour, out.minute);
            out.utcTimeStr = tbuf;
        } else if (entityType == 9 && versionFlag == 0 && bodyLenBytes >= 2) {
            // Type 9: Audio Information (Clause 6.4.3.10)
            int shortId  = static_cast<int>(br.read(2));
            int streamId = static_cast<int>(br.read(2));

            // Capture exact raw bytes for FDK-AAC DrmRawSdcAudioConfig_Parse (starting at audioCoding)
            std::vector<uint8_t> rawCfg;
            rawCfg.reserve(static_cast<size_t>(bodyLenBytes));
            size_t cfgBitPos = br.pos();
            for (int b = 0; b < bodyLenBytes; ++b) {
                uint8_t byteVal = 0;
                for (int k = 0; k < 8; ++k) {
                    byteVal = static_cast<uint8_t>((byteVal << 1) | (bits[cfgBitPos + static_cast<size_t>(b * 8 + k)] & 1u));
                }
                rawCfg.push_back(byteVal);
            }

            SdcAudioInfo ai;
            ai.valid           = true;
            ai.shortId         = shortId;
            ai.streamId        = streamId;
            ai.audioCoding     = static_cast<int>(br.read(2));
            ai.sbrFlag         = (br.read(1) != 0);
            ai.audioMode       = static_cast<int>(br.read(2));
            ai.samplingRateIdx = static_cast<int>(br.read(3));
            ai.textFlag        = (br.read(1) != 0);
            ai.enhancementFlag = (br.read(1) != 0);
            ai.coderField      = static_cast<int>(br.read(5));
            br.skip(1); // rfa
            ai.sampleRateHz    = drmSampleRateHz(ai.audioCoding, ai.samplingRateIdx);
            ai.rawSdcConfig    = std::move(rawCfg);

            if (shortId >= 0 && shortId < 4) {
                out.audio[shortId] = std::move(ai);
            }
        } else if (entityType == 12 && bodyLenBytes >= 5) {
            // Type 12: Language and Country (Clause 6.4.3.13)
            int shortId = static_cast<int>(br.read(2));
            br.skip(2); // rfu
            char lang[4] = {};
            for (int i = 0; i < 3; ++i) lang[i] = static_cast<char>(br.read(8));
            char ctry[3] = {};
            for (int i = 0; i < 2; ++i) ctry[i] = static_cast<char>(br.read(8));
            if (shortId >= 0 && shortId < 4) {
                out.services[shortId].isoLanguage = lang;
                out.services[shortId].isoCountry  = ctry;
            }
        }

        // Advance cleanly to next entity boundary
        size_t consumed = br.pos() - entityStartPos;
        if (consumed < bodyBitsTotal) {
            br.skip(bodyBitsTotal - consumed);
        }
    }

    return true;
}

std::vector<uint8_t> buildSdcBits(Mode m, int specOcc, int sdcMode, const SdcData& sdc) {
    const int nDataBytes = getSdcDataBytes(m, specOcc, sdcMode);
    if (nDataBytes <= 0) return {};

    BitWriter bw;
    bw.write(static_cast<uint32_t>(sdc.afsIndex & 0xF), 4);

    // Entity Type 0: Multiplex Description
    if (sdc.hasMuxDesc && sdc.numStreams > 0) {
        int nSt = std::min(4, sdc.numStreams);
        bw.write(static_cast<uint32_t>(nSt * 3), 7);
        bw.write(0u, 1); // version 0
        bw.write(0u, 4); // type 0
        bw.write(static_cast<uint32_t>(sdc.protLevelA & 3), 2);
        bw.write(static_cast<uint32_t>(sdc.protLevelB & 3), 2);
        for (int st = 0; st < nSt; ++st) {
            bw.write(static_cast<uint32_t>(sdc.streams[st].bytesPartA & 0xFFF), 12);
            bw.write(static_cast<uint32_t>(sdc.streams[st].bytesPartB & 0xFFF), 12);
        }
    }

    // Entity Type 1: Labels
    for (int sid = 0; sid < 4; ++sid) {
        if (!sdc.services[sid].hasLabel || sdc.services[sid].label.empty()) continue;
        size_t len = std::min<size_t>(64, sdc.services[sid].label.size());
        bw.write(static_cast<uint32_t>(len), 7);
        bw.write(0u, 1);
        bw.write(1u, 4); // type 1
        bw.write(static_cast<uint32_t>(sid), 2);
        bw.write(0u, 2);
        for (size_t i = 0; i < len; ++i) {
            bw.writeByte(static_cast<uint8_t>(sdc.services[sid].label[i]));
        }
    }

    // Entity Type 9: Audio Information
    for (int sid = 0; sid < 4; ++sid) {
        const auto& ai = sdc.audio[sid];
        if (!ai.valid) continue;
        int extraCfgBytes = (ai.rawSdcConfig.size() > 2) ? static_cast<int>(ai.rawSdcConfig.size() - 2) : 0;
        bw.write(static_cast<uint32_t>(2 + extraCfgBytes), 7);
        bw.write(0u, 1);
        bw.write(9u, 4); // type 9
        bw.write(static_cast<uint32_t>(ai.shortId & 3), 2);
        bw.write(static_cast<uint32_t>(ai.streamId & 3), 2);
        bw.write(static_cast<uint32_t>(ai.audioCoding & 3), 2);
        bw.write(ai.sbrFlag ? 1u : 0u, 1);
        bw.write(static_cast<uint32_t>(ai.audioMode & 3), 2);
        bw.write(static_cast<uint32_t>(ai.samplingRateIdx & 7), 3);
        bw.write(ai.textFlag ? 1u : 0u, 1);
        bw.write(ai.enhancementFlag ? 1u : 0u, 1);
        bw.write(static_cast<uint32_t>(ai.coderField & 0x1F), 5);
        bw.write(0u, 1); // rfa
        for (int b = 0; b < extraCfgBytes; ++b) {
            bw.writeByte(ai.rawSdcConfig[static_cast<size_t>(2 + b)]);
        }
    }

    // Entity Type 8: Time and Date (Clause 6.4.3.9 — 17-bit MJD + 5-bit hour + 6-bit minute = 4 + 24 bits)
    if (sdc.hasTime && sdc.year >= 1900 && sdc.month >= 1 && sdc.month <= 12 && sdc.day >= 1 && sdc.day <= 31) {
        int a = (14 - sdc.month) / 12;
        int y = sdc.year + 4800 - a;
        int mo = sdc.month + 12 * a - 3;
        int jdn = sdc.day + (153 * mo + 2) / 5 + 365 * y + y / 4 - y / 100 + y / 400 - 32045;
        int mjd = std::max(0, jdn - 2400001);
        bw.write(3u, 7); // bodyLenBytes = 3 (total 4 + 24 = 28 bits)
        bw.write(0u, 1); // version 0
        bw.write(8u, 4); // type 8
        bw.write(static_cast<uint32_t>(mjd & 0x1FFFF), 17);
        bw.write(static_cast<uint32_t>(sdc.hour & 0x1F), 5);
        bw.write(static_cast<uint32_t>(sdc.minute & 0x3F), 6);
    }

    // Pad data field to exact `4 + nDataBytes * 8` bits
    size_t targetDataBits = static_cast<size_t>(4 + nDataBytes * 8);
    if (bw.size() > targetDataBits) {
        bw.bits().resize(targetDataBits);
    } else {
        while (bw.size() < targetDataBits) bw.write(0u, 1);
    }

    // Append CRC-16 over {0000 | afs_index, data_field}
    std::vector<uint8_t> crcIn;
    crcIn.reserve(4 + targetDataBits);
    crcIn.insert(crcIn.end(), 4, 0);
    crcIn.insert(crcIn.end(), bw.bits().begin(), bw.bits().end());
    uint16_t crc = calcCrc16(crcIn.data(), crcIn.size());
    bw.write(crc, 16);

    return bw.bits();
}

// ============================================================================
// Text Message Application (ETSI ES 201 980 Clause 6.5)
// ============================================================================

void DrmTextDecoder::reset() {
    inSegment_ = false;
    segBuf_.clear();
    expectedLen_ = 0;
    lastToggle_ = -1;
    for (int i = 0; i < 8; ++i) {
        segments_[i].clear();
        segReceived_[i] = false;
    }
    lastSegIdx_ = -1;
    currentText_.clear();
}

void DrmTextDecoder::feed4Bytes(const uint8_t bytes[4]) {
    if (bytes[0] == 0xFF && bytes[1] == 0xFF && bytes[2] == 0xFF && bytes[3] == 0xFF) {
        inSegment_ = true;
        segBuf_.clear();
        expectedLen_ = 0;
        return;
    }
    if (!inSegment_) return;

    for (int i = 0; i < 4; ++i) segBuf_.push_back(bytes[i]);

    if (expectedLen_ == 0 && segBuf_.size() >= 2) {
        bool cmdFlag = ((segBuf_[0] >> 4) & 1u) != 0;
        int field1 = segBuf_[0] & 0x0Fu;
        int bodyBytes = cmdFlag ? 0 : (field1 + 1);
        expectedLen_ = 2 + bodyBytes + 2; // 2-byte header + body + 2-byte CRC-16
    }

    if (expectedLen_ > 0 && static_cast<int>(segBuf_.size()) >= expectedLen_) {
        finalizeSegment();
        inSegment_ = false;
        segBuf_.clear();
        expectedLen_ = 0;
    }
}

void DrmTextDecoder::finalizeSegment() {
    if (expectedLen_ < 4 || static_cast<int>(segBuf_.size()) < expectedLen_) return;

    uint16_t calcCrc = calcCrc16Bytes(segBuf_.data(), static_cast<size_t>(expectedLen_ - 2));
    uint16_t rxCrc = static_cast<uint16_t>((segBuf_[static_cast<size_t>(expectedLen_ - 2)] << 8)
                                         |  segBuf_[static_cast<size_t>(expectedLen_ - 1)]);
    if (calcCrc != rxCrc) return;

    int toggle   = (segBuf_[0] >> 7) & 1;
    bool first   = ((segBuf_[0] >> 6) & 1) != 0;
    bool last    = ((segBuf_[0] >> 5) & 1) != 0;
    bool cmdFlag = ((segBuf_[0] >> 4) & 1) != 0;
    int field1   = segBuf_[0] & 0x0F;
    int field2   = (segBuf_[1] >> 4) & 0x0F;

    if (cmdFlag) {
        if (field1 == 1) {
            currentText_.clear();
            for (int i = 0; i < 8; ++i) { segments_[i].clear(); segReceived_[i] = false; }
            lastSegIdx_ = -1;
        }
        return;
    }

    if (lastToggle_ != -1 && toggle != lastToggle_) {
        for (int i = 0; i < 8; ++i) { segments_[i].clear(); segReceived_[i] = false; }
        lastSegIdx_ = -1;
    }
    lastToggle_ = toggle;

    int segIdx = first ? 0 : (field2 & 0x07);
    if (segIdx < 0 || segIdx >= 8) return;

    int bodyBytes = field1 + 1;
    std::string body;
    body.reserve(static_cast<size_t>(bodyBytes));
    for (int i = 0; i < bodyBytes; ++i) {
        uint8_t ch = segBuf_[static_cast<size_t>(2 + i)];
        if (ch == 0x0A || ch == 0x0B) body.push_back(' ');
        else if (ch >= 0x20 || ch >= 0x80) body.push_back(static_cast<char>(ch));
    }
    segments_[segIdx] = body;
    segReceived_[segIdx] = true;
    if (last) lastSegIdx_ = segIdx;

    if (lastSegIdx_ >= 0) {
        bool complete = true;
        for (int i = 0; i <= lastSegIdx_; ++i) {
            if (!segReceived_[i]) { complete = false; break; }
        }
        if (complete) {
            std::string full;
            for (int i = 0; i <= lastSegIdx_; ++i) full += segments_[i];
            currentText_ = full;
        }
    }
}

std::vector<uint8_t> encodeTextMessageStream(const std::string& text, bool toggleBit) {
    std::vector<uint8_t> out;
    if (text.empty()) return out;

    int totalSegs = std::min(8, static_cast<int>((text.size() + 15) / 16));
    for (int s = 0; s < totalSegs; ++s) {
        // 4-byte sync marker 0xFFFFFFFF
        out.insert(out.end(), {0xFF, 0xFF, 0xFF, 0xFF});

        size_t pos = static_cast<size_t>(s * 16);
        size_t len = std::min<size_t>(16, text.size() - pos);
        bool first = (s == 0);
        bool last  = (s == totalSegs - 1);

        std::vector<uint8_t> seg;
        uint8_t h0 = static_cast<uint8_t>(
            ((toggleBit ? 1 : 0) << 7) |
            ((first ? 1 : 0) << 6) |
            ((last ? 1 : 0) << 5) |
            ((len - 1) & 0x0F));
        uint8_t h1 = static_cast<uint8_t>((first ? 0x0F : (s & 0x07)) << 4);
        seg.push_back(h0);
        seg.push_back(h1);
        for (size_t i = 0; i < len; ++i) seg.push_back(static_cast<uint8_t>(text[pos + i]));

        uint16_t crc = calcCrc16Bytes(seg.data(), seg.size());
        seg.push_back(static_cast<uint8_t>((crc >> 8) & 0xFF));
        seg.push_back(static_cast<uint8_t>(crc & 0xFF));
        while (seg.size() % 4 != 0) seg.push_back(0x00);

        out.insert(out.end(), seg.begin(), seg.end());
    }
    return out;
}

// ============================================================================
// Fraunhofer FDK-AAC Native DRM Audio Decoder (xHE-AAC + DRM HE-AAC + Raw AAC-LC)
// ============================================================================

DrmAudioDecoder::DrmAudioDecoder() = default;

DrmAudioDecoder::~DrmAudioDecoder() {
    closeHandle();
}

void DrmAudioDecoder::closeHandle() {
#ifdef HAVE_FDK_AAC
    if (handle_) {
        aacDecoder_Close(static_cast<HANDLE_AACDECODER>(handle_));
        handle_ = nullptr;
    }
#endif
    stats_.decoderReady = false;
    stats_.decodingAudio = false;
}

void DrmAudioDecoder::reset() {
    closeHandle();
    lastRawConfig_.clear();
    modeEPartA_.clear();
    modeEPartB_.clear();
    modeEHasFirstHalf_ = false;
    xhePayloadBuf_.clear();
    xheSynced_ = false;
    resampPos_ = 0.0;
    resampPrev_ = 0.0f;
    stats_ = AudioDecodeStats{};
}

bool DrmAudioDecoder::testDrmSdcConfig(const std::vector<uint8_t>& rawSdcConfig) {
#ifdef HAVE_FDK_AAC
    if (rawSdcConfig.size() < 2) return false;
    HANDLE_AACDECODER h = aacDecoder_Open(TT_DRM, 1);
    if (!h) return false;
    UCHAR* confPtr = const_cast<UCHAR*>(rawSdcConfig.data());
    UINT confLen = static_cast<UINT>(rawSdcConfig.size());
    AAC_DECODER_ERROR err = aacDecoder_ConfigRaw(h, &confPtr, &confLen);
    aacDecoder_Close(h);
    return (err == AAC_DEC_OK);
#else
    (void)rawSdcConfig;
    return false;
#endif
}

bool DrmAudioDecoder::configure(Mode mode, const SdcAudioInfo& audioInfo) {
    if (!audioInfo.valid || audioInfo.rawSdcConfig.size() < 2) return false;
    if (handle_ && mode_ == mode && lastRawConfig_ == audioInfo.rawSdcConfig) {
        return true;
    }

    reset();
    mode_ = mode;
    audioInfo_ = audioInfo;
    lastRawConfig_ = audioInfo.rawSdcConfig;
    isRawMp4Test_ = (audioInfo.audioCoding == 0 && audioInfo.coderField == 0x1F);

#ifdef HAVE_FDK_AAC
    if (isRawMp4Test_) {
        // Internal offline test mode: standard MPEG-4 AAC-LC 960-sample frame via TT_MP4_RAW
        HANDLE_AACDECODER h = aacDecoder_Open(TT_MP4_RAW, 1);
        if (!h) return false;

        // Build 2-byte AudioSpecificConfig:
        // objectType=2 (AAC-LC, 5 bits), srIdx (4 bits: 6=24kHz, 3=48kHz, 9=12kHz), chCfg (4 bits),
        // frameLengthFlag=0 (1024 samples, 1 bit), dependsOnCore=0 (1 bit), extFlag=0 (1 bit)
        int mp4SrIdx = 6; // 24 kHz
        if (audioInfo.sampleRateHz == 48000) mp4SrIdx = 3;
        else if (audioInfo.sampleRateHz == 12000) mp4SrIdx = 9;
        int chCfg = (audioInfo.audioMode == 2) ? 2 : 1;
        uint16_t asc16 = static_cast<uint16_t>((2u << 11) | ((mp4SrIdx & 0xF) << 7) | ((chCfg & 0xF) << 3));
        UCHAR ascBytes[2] = { static_cast<UCHAR>((asc16 >> 8) & 0xFF), static_cast<UCHAR>(asc16 & 0xFF) };
        UCHAR* pAsc = ascBytes;
        UINT ascLen = 2;
        if (aacDecoder_ConfigRaw(h, &pAsc, &ascLen) != AAC_DEC_OK) {
            aacDecoder_Close(h);
            return false;
        }
        handle_ = h;
        stats_.decoderReady = true;
        stats_.codecSampleRateHz = audioInfo.sampleRateHz;
        stats_.codecChannels = chCfg;
        stats_.codecDescription = "AAC-LC " + std::to_string(audioInfo.sampleRateHz / 1000) + " kHz";
        return true;
    }

    // Standard ETSI ES 201 980 Over-the-Air DRM30 / DRM+ (xHE-AAC USAC or DRM HE-AAC/SBR/PS)
    HANDLE_AACDECODER h = aacDecoder_Open(TT_DRM, 1);
    if (!h) return false;

    UCHAR* confPtr = const_cast<UCHAR*>(audioInfo.rawSdcConfig.data());
    UINT confLen = static_cast<UINT>(audioInfo.rawSdcConfig.size());
    AAC_DECODER_ERROR err = aacDecoder_ConfigRaw(h, &confPtr, &confLen);
    if (err != AAC_DEC_OK) {
        aacDecoder_Close(h);
        return false;
    }

    handle_ = h;
    stats_.decoderReady = true;
    stats_.codecSampleRateHz = audioInfo.sampleRateHz * (audioInfo.sbrFlag ? 2 : 1);
    stats_.codecChannels = (audioInfo.audioMode == 0) ? 1 : 2;
    if (audioInfo.audioCoding == 3) {
        stats_.codecDescription = std::string("xHE-AAC (USAC) ")
            + (audioInfo.audioMode == 2 ? "Stereo " : "Mono ")
            + std::to_string(audioInfo.sampleRateHz / 1000) + " kHz";
    } else {
        stats_.codecDescription = std::string(audioInfo.sbrFlag ? "HE-AAC (SBR" : "DRM-AAC (")
            + (audioInfo.audioMode == 1 ? "+PS) " : audioInfo.audioMode == 2 ? " Stereo) " : " Mono) ")
            + std::to_string(stats_.codecSampleRateHz / 1000) + " kHz";
    }
    return true;
#else
    return false;
#endif
}

bool DrmAudioDecoder::decodeLogicalFrame(const uint8_t* partA, size_t lenA,
                                         const uint8_t* partB, size_t lenB,
                                         std::vector<float>& outPcm48k)
{
    if (!handle_) return false;

    // Mode E maps 1 audio superframe across 2 consecutive logical frames (ETSI Clause 5.2, Fig 3)
    if (mode_ == Mode::E) {
        if (!modeEHasFirstHalf_) {
            modeEPartA_.assign(partA, partA + lenA);
            modeEPartB_.assign(partB, partB + lenB);
            modeEHasFirstHalf_ = true;
            return true;
        }
        modeEPartA_.insert(modeEPartA_.end(), partA, partA + lenA);
        modeEPartB_.insert(modeEPartB_.end(), partB, partB + lenB);
        modeEHasFirstHalf_ = false;
        if (audioInfo_.audioCoding == 3) {
            std::vector<uint8_t> full = modeEPartA_;
            full.insert(full.end(), modeEPartB_.begin(), modeEPartB_.end());
            return decodeXheAacSuperFrame(full.data(), full.size(), outPcm48k);
        }
        return decodeAacSuperFrame(modeEPartA_.data(), modeEPartA_.size(),
                                   modeEPartB_.data(), modeEPartB_.size(), outPcm48k);
    }

    if (audioInfo_.audioCoding == 3) {
        // xHE-AAC uses EEP only (all in Part B, or Part A + Part B concatenated)
        if (lenA == 0) {
            return decodeXheAacSuperFrame(partB, lenB, outPcm48k);
        }
        std::vector<uint8_t> full;
        full.reserve(lenA + lenB);
        full.insert(full.end(), partA, partA + lenA);
        full.insert(full.end(), partB, partB + lenB);
        return decodeXheAacSuperFrame(full.data(), full.size(), outPcm48k);
    }

    return decodeAacSuperFrame(partA, lenA, partB, lenB, outPcm48k);
}

bool DrmAudioDecoder::decodeAacSuperFrame(const uint8_t* partA, size_t lenA,
                                          const uint8_t* partB, size_t lenB,
                                          std::vector<float>& outPcm48k)
{
    // ETSI ES 201 980 Clause 5.4.1, Tables 10 & 11 (Page 37)
    int numFrames = 10;
    if (mode_ == Mode::E) {
        numFrames = (audioInfo_.sampleRateHz <= 24000) ? 5 : 10;
    } else {
        numFrames = (audioInfo_.sampleRateHz <= 12000) ? 5 : 10;
    }

    const int numBorders = numFrames - 1;
    const size_t headerBytes = (numFrames == 10) ? 14 : 6; // 9*12+4=112 bits=14B; 4*12=48 bits=6B
    const size_t totalBytes = lenA + lenB;
    if (totalBytes <= headerBytes + static_cast<size_t>(numFrames)) return false;

    std::vector<uint8_t> sf;
    sf.reserve(totalBytes);
    if (partA && lenA > 0) sf.insert(sf.end(), partA, partA + lenA);
    if (partB && lenB > 0) sf.insert(sf.end(), partB, partB + lenB);

    const size_t audioPayloadLen = totalBytes - headerBytes - static_cast<size_t>(numFrames);

    // Higher-protected bytes per frame (UEP: partA contains header + numFrames * (hpBytes + 1 CRC byte))
    size_t hpPerFrame = 0;
    if (lenA > headerBytes + static_cast<size_t>(numFrames)) {
        hpPerFrame = (lenA - headerBytes - static_cast<size_t>(numFrames)) / static_cast<size_t>(numFrames);
    }

    // Parse 12-bit frame borders from header (ETSI Table 11)
    std::vector<size_t> frameLengths(static_cast<size_t>(numFrames), 0);
    size_t prevBorder = 0;
    size_t bitPos = 0;
    for (int n = 0; n < numBorders; ++n) {
        uint32_t b12 = 0;
        for (int k = 0; k < 12; ++k) {
            size_t byteIdx = bitPos / 8;
            int bitOff = 7 - static_cast<int>(bitPos % 8);
            b12 = (b12 << 1) | ((sf[byteIdx] >> bitOff) & 1u);
            bitPos++;
        }
        size_t border = static_cast<size_t>(b12);
        while (border < prevBorder) border += 4096; // Table 11 Note 2 wrap handling
        if (border > audioPayloadLen) return false;
        frameLengths[static_cast<size_t>(n)] = border - prevBorder;
        prevBorder = border;
    }
    if (prevBorder > audioPayloadLen) return false;
    frameLengths[static_cast<size_t>(numBorders)] = audioPayloadLen - prevBorder;

    // Extract higher-protected blocks + 8-bit CRC per frame
    std::vector<std::vector<uint8_t>> frames(static_cast<size_t>(numFrames));
    std::vector<uint8_t> crcBytes(static_cast<size_t>(numFrames), 0);
    size_t rd = headerBytes;
    for (int f = 0; f < numFrames; ++f) {
        frames[static_cast<size_t>(f)].reserve(frameLengths[static_cast<size_t>(f)] + 1);
        if (!isRawMp4Test_) {
            // FDK-AAC TT_DRM expects 1-byte CRC first, followed by audio_frame bytes!
            frames[static_cast<size_t>(f)].push_back(0); // placeholder for CRC
        }
        size_t hpCopy = std::min(hpPerFrame, frameLengths[static_cast<size_t>(f)]);
        if (rd + hpCopy + 1 > sf.size()) return false;
        frames[static_cast<size_t>(f)].insert(frames[static_cast<size_t>(f)].end(),
                                              sf.begin() + static_cast<ptrdiff_t>(rd),
                                              sf.begin() + static_cast<ptrdiff_t>(rd + hpCopy));
        rd += hpCopy;
        crcBytes[static_cast<size_t>(f)] = sf[rd++];
        if (!isRawMp4Test_) {
            frames[static_cast<size_t>(f)][0] = crcBytes[static_cast<size_t>(f)];
        }
    }

    // Append lower-protected bytes for each frame
    for (int f = 0; f < numFrames; ++f) {
        size_t hpUsed = std::min(hpPerFrame, frameLengths[static_cast<size_t>(f)]);
        size_t lpBytes = frameLengths[static_cast<size_t>(f)] - hpUsed;
        if (rd + lpBytes > sf.size()) return false;
        frames[static_cast<size_t>(f)].insert(frames[static_cast<size_t>(f)].end(),
                                              sf.begin() + static_cast<ptrdiff_t>(rd),
                                              sf.begin() + static_cast<ptrdiff_t>(rd + lpBytes));
        rd += lpBytes;
    }

    bool anyOk = false;
    for (int f = 0; f < numFrames; ++f) {
        bool conceal = false;
        if (isRawMp4Test_) {
            // Verify CRC-8 over entire raw frame in test mode
            uint8_t check = calcCrc8Bytes(frames[static_cast<size_t>(f)].data(),
                                          frames[static_cast<size_t>(f)].size());
            if (check != crcBytes[static_cast<size_t>(f)]) {
                stats_.auCrcErrors++;
                conceal = true;
            }
        }
        if (decodeAccessUnit(frames[static_cast<size_t>(f)].data(),
                             frames[static_cast<size_t>(f)].size(),
                             conceal, outPcm48k)) {
            anyOk = true;
        }
    }
    return anyOk;
}

bool DrmAudioDecoder::decodeXheAacSuperFrame(const uint8_t* data, size_t len,
                                             std::vector<float>& outPcm48k)
{
    // ETSI ES 201 980 Clause 5.3.1.1 - 5.3.1.3 (Pages 25-27)
    if (!data || len < 4) return false;

    uint8_t hdrByte = data[0];
    uint8_t hdrCrc  = data[1];
    int borderCount = (hdrByte >> 4) & 0x0F;

    if (calcCrc8Bytes(&hdrByte, 1) != hdrCrc) {
        // Fallback per Clause 5.3.1.1 Note: recover borderCount from last directory entry
        if (len >= 4) {
            borderCount = data[len - 1] & 0x0F;
        } else {
            return false;
        }
    }

    const size_t dirBytes = static_cast<size_t>(borderCount) * 2;
    if (2 + dirBytes > len) return false;
    const size_t payloadLen = len - 2 - dirBytes;
    const uint8_t* payload = data + 2;
    const uint8_t* dir     = data + 2 + payloadLen;

    // Parse border indices in chronological order (directory is stored in reverse order!)
    std::vector<int> borders;
    borders.reserve(static_cast<size_t>(borderCount));
    for (int i = borderCount - 1; i >= 0; --i) {
        uint16_t entry = static_cast<uint16_t>((dir[static_cast<size_t>(2 * i)] << 8)
                                             |  dir[static_cast<size_t>(2 * i + 1)]);
        int idx12 = (entry >> 4) & 0x0FFF;
        borders.push_back(idx12);
    }

    const size_t prevLen = xhePayloadBuf_.size();
    xhePayloadBuf_.insert(xhePayloadBuf_.end(), payload, payload + payloadLen);

    // Extract every completed xHE-AAC audio frame = [USAC AU bytes] + [2-byte CRC-16]
    bool anyOk = false;
    size_t consumed = 0;

    for (size_t b = 0; b < borders.size(); ++b) {
        int rawIdx = borders[b];
        size_t absBorder = 0;
        if (rawIdx == 0xFFF) {
            absBorder = (prevLen >= 1) ? (prevLen - 1) : 0;
        } else if (rawIdx == 0xFFE) {
            absBorder = (prevLen >= 2) ? (prevLen - 2) : 0;
        } else {
            absBorder = prevLen + static_cast<size_t>(rawIdx);
        }

        if (absBorder > xhePayloadBuf_.size()) continue;

        if (!xheSynced_) {
            // Discard leading partial fragment before first border
            consumed = absBorder;
            xheSynced_ = true;
            continue;
        }

        if (absBorder > consumed + 2) {
            const uint8_t* framePtr = xhePayloadBuf_.data() + consumed;
            size_t frameLen = absBorder - consumed;
            size_t auLen = frameLen - 2;
            uint16_t rxCrc = static_cast<uint16_t>((framePtr[auLen] << 8) | framePtr[auLen + 1]);
            uint16_t calcCrc = calcCrc16Bytes(framePtr, auLen);
            bool crcBad = (rxCrc != calcCrc);
            if (crcBad) stats_.auCrcErrors++;
            if (decodeAccessUnit(framePtr, auLen, crcBad, outPcm48k)) {
                anyOk = true;
            }
        }
        consumed = absBorder;
    }

    if (consumed > 0 && consumed <= xhePayloadBuf_.size()) {
        // Keep up to 2 trailing bytes if needed for delayed 0xFFE/0xFFF border
        xhePayloadBuf_.erase(xhePayloadBuf_.begin(), xhePayloadBuf_.begin() + static_cast<ptrdiff_t>(consumed));
    }
    // Cap runaway buffer if stream loses borders
    if (xhePayloadBuf_.size() > 8192) {
        xhePayloadBuf_.clear();
        xheSynced_ = false;
    }

    return anyOk;
}

bool DrmAudioDecoder::decodeAccessUnit(const uint8_t* auBytes, size_t auLen,
                                       bool conceal, std::vector<float>& outPcm48k)
{
#ifdef HAVE_FDK_AAC
    if (!handle_) return false;
    HANDLE_AACDECODER h = static_cast<HANDLE_AACDECODER>(handle_);

    INT_PCM pcmBuf[4096];
    UINT flags = conceal ? AACDEC_CONCEAL : 0u;

    if (!conceal && auBytes && auLen > 0) {
        UCHAR* inPtr = const_cast<UCHAR*>(auBytes);
        UINT bufSize = static_cast<UINT>(auLen);
        UINT valid   = static_cast<UINT>(auLen);
        AAC_DECODER_ERROR fillErr = aacDecoder_Fill(h, &inPtr, &bufSize, &valid);
        if (fillErr != AAC_DEC_OK) {
            flags = AACDEC_CONCEAL;
        }
    }

    AAC_DECODER_ERROR decErr = aacDecoder_DecodeFrame(h, pcmBuf, static_cast<INT>(sizeof(pcmBuf) / sizeof(INT_PCM)), flags);
    if (!IS_OUTPUT_VALID(decErr)) {
        // Retry with concealment if first frame failed CRC inside FDK
        if (!conceal) {
            stats_.auCrcErrors++;
            decErr = aacDecoder_DecodeFrame(h, pcmBuf, static_cast<INT>(sizeof(pcmBuf) / sizeof(INT_PCM)), AACDEC_CONCEAL);
        }
        if (!IS_OUTPUT_VALID(decErr)) return false;
    }

    CStreamInfo* si = aacDecoder_GetStreamInfo(h);
    if (!si || si->sampleRate <= 0 || si->numChannels <= 0 || si->frameSize <= 0) return false;

    stats_.codecSampleRateHz = si->sampleRate;
    stats_.codecChannels     = si->numChannels;
    stats_.auDecoded++;
    stats_.decodingAudio = true;

    resampleTo48k(pcmBuf, si->frameSize, si->numChannels, si->sampleRate, outPcm48k);
    return true;
#else
    (void)auBytes; (void)auLen; (void)conceal; (void)outPcm48k;
    return false;
#endif
}

void DrmAudioDecoder::resampleTo48k(const int16_t* pcmIn, int numFrames, int channels,
                                    int inRateHz, std::vector<float>& outPcm48k)
{
    if (numFrames <= 0 || channels <= 0 || inRateHz <= 0) return;

    // Downmix to mono float [-1, +1]
    std::vector<float> mono(static_cast<size_t>(numFrames));
    const float scale = 1.0f / (32768.0f * static_cast<float>(channels));
    for (int i = 0; i < numFrames; ++i) {
        float sum = 0.0f;
        for (int c = 0; c < channels; ++c) {
            sum += static_cast<float>(pcmIn[i * channels + c]);
        }
        mono[static_cast<size_t>(i)] = sum * scale;
    }

    if (inRateHz == 48000) {
        outPcm48k.insert(outPcm48k.end(), mono.begin(), mono.end());
        resampPrev_ = mono.back();
        return;
    }

    // Linear interpolation resampler to 48000 Hz
    const double step = static_cast<double>(inRateHz) / 48000.0;
    while (resampPos_ < static_cast<double>(numFrames)) {
        int i1 = static_cast<int>(std::floor(resampPos_));
        float frac = static_cast<float>(resampPos_ - static_cast<double>(i1));
        float s0 = (i1 <= 0) ? resampPrev_ : mono[static_cast<size_t>(i1 - 1)];
        float s1 = mono[static_cast<size_t>(std::min(numFrames - 1, std::max(0, i1)))];
        outPcm48k.push_back(s0 + frac * (s1 - s0));
        resampPos_ += step;
    }
    resampPos_ -= static_cast<double>(numFrames);
    resampPrev_ = mono.back();
}

// ============================================================================
// Offline Self-Test AAC Encoder (vendored FDK-AAC -> ETSI aac_super_frame)
// ============================================================================

DrmTestAudioEncoder::DrmTestAudioEncoder() = default;

DrmTestAudioEncoder::~DrmTestAudioEncoder() {
    close();
}

void DrmTestAudioEncoder::close() {
#ifdef HAVE_FDK_AAC
    if (encHandle_) {
        HANDLE_AACENCODER h = static_cast<HANDLE_AACENCODER>(encHandle_);
        aacEncClose(&h);
        encHandle_ = nullptr;
    }
#endif
}

bool DrmTestAudioEncoder::init(int sampleRateHz, int bitrateBps, int /*targetSuperFrameBytes*/) {
    close();
    sampleRateHz_ = sampleRateHz;
    bitrateBps_ = bitrateBps;
#ifdef HAVE_FDK_AAC
    HANDLE_AACENCODER h = nullptr;
    if (aacEncOpen(&h, 0, 1) != AACENC_OK || !h) return false;
    if (aacEncoder_SetParam(h, AACENC_AOT, AOT_AAC_LC) != AACENC_OK ||
        aacEncoder_SetParam(h, AACENC_SAMPLERATE, static_cast<UINT>(sampleRateHz)) != AACENC_OK ||
        aacEncoder_SetParam(h, AACENC_CHANNELMODE, MODE_1) != AACENC_OK ||
        aacEncoder_SetParam(h, AACENC_BITRATE, static_cast<UINT>(bitrateBps)) != AACENC_OK ||
        aacEncoder_SetParam(h, AACENC_TRANSMUX, TT_MP4_RAW) != AACENC_OK ||
        aacEncEncode(h, nullptr, nullptr, nullptr, nullptr) != AACENC_OK) {
        aacEncClose(&h);
        return false;
    }
    encHandle_ = h;
    return true;
#else
    return false;
#endif
}

bool DrmTestAudioEncoder::encodeSuperFrame(const float* monoPcm, size_t numSamples,
                                           int numAudioFrames, int targetBytes,
                                           std::vector<uint8_t>& outSuperFrame)
{
#ifdef HAVE_FDK_AAC
    if (!encHandle_ || !monoPcm || numAudioFrames <= 0) return false;
    HANDLE_AACENCODER h = static_cast<HANDLE_AACENCODER>(encHandle_);

    const size_t headerBytes = (numAudioFrames == 10) ? 14 : 6;
    const size_t maxPayload = (static_cast<size_t>(targetBytes) > headerBytes + static_cast<size_t>(numAudioFrames))
        ? (static_cast<size_t>(targetBytes) - headerBytes - static_cast<size_t>(numAudioFrames))
        : 0;
    if (maxPayload < 32) return false;

    std::vector<std::vector<uint8_t>> aus(static_cast<size_t>(numAudioFrames));
    std::vector<int16_t> pcm16(1024);
    std::vector<uint8_t> outBuf(1024);

    size_t totalAuBytes = 0;
    for (int f = 0; f < numAudioFrames; ++f) {
        for (size_t i = 0; i < 1024; ++i) {
            size_t idx = static_cast<size_t>(f * 1024) + i;
            float s = (idx < numSamples) ? monoPcm[idx] : 0.0f;
            s = std::max(-0.99f, std::min(0.99f, s));
            pcm16[i] = static_cast<int16_t>(s * 32767.0f);
        }

        void* inPtr = pcm16.data();
        INT inId = IN_AUDIO_DATA;
        INT inSize = static_cast<INT>(pcm16.size() * sizeof(int16_t));
        INT inElem = sizeof(int16_t);
        AACENC_BufDesc inDesc{};
        inDesc.numBufs = 1;
        inDesc.bufs = &inPtr;
        inDesc.bufferIdentifiers = &inId;
        inDesc.bufSizes = &inSize;
        inDesc.bufElSizes = &inElem;

        void* outPtr = outBuf.data();
        INT outId = OUT_BITSTREAM_DATA;
        INT outSize = static_cast<INT>(outBuf.size());
        INT outElem = 1;
        AACENC_BufDesc outDesc{};
        outDesc.numBufs = 1;
        outDesc.bufs = &outPtr;
        outDesc.bufferIdentifiers = &outId;
        outDesc.bufSizes = &outSize;
        outDesc.bufElSizes = &outElem;

        AACENC_InArgs inArgs{};
        inArgs.numInSamples = 1024;
        AACENC_OutArgs outArgs{};

        if (aacEncEncode(h, &inDesc, &outDesc, &inArgs, &outArgs) != AACENC_OK) return false;
        aus[static_cast<size_t>(f)].assign(outBuf.begin(), outBuf.begin() + outArgs.numOutBytes);
        totalAuBytes += static_cast<size_t>(outArgs.numOutBytes);
    }

    // Ensure all frames fit cleanly inside `maxPayload`; pad last frame to exact maxPayload
    // BEFORE computing its CRC-8 so decoder's derived frame length matches CRC byte count.
    if (totalAuBytes > maxPayload) return false;
    if (totalAuBytes < maxPayload) {
        aus.back().resize(aus.back().size() + (maxPayload - totalAuBytes), 0x00);
    }

    // Pack ETSI Table 10 & Table 11 EEP audio superframe:
    // [header (12-bit borders + 4-bit pad if 10 frames)] [numFrames CRC-8 bytes] [payload bytes]
    outSuperFrame.assign(static_cast<size_t>(targetBytes), 0);
    size_t bitPos = 0;
    size_t borderAcc = 0;
    for (int f = 0; f < numAudioFrames - 1; ++f) {
        borderAcc += aus[static_cast<size_t>(f)].size();
        uint32_t b12 = static_cast<uint32_t>(borderAcc & 0xFFF);
        for (int k = 11; k >= 0; --k) {
            if ((b12 >> k) & 1u) {
                outSuperFrame[bitPos / 8] |= static_cast<uint8_t>(1u << (7 - (bitPos % 8)));
            }
            bitPos++;
        }
    }

    size_t wr = headerBytes;
    // EEP: higher_protected_bytes = 0, so `numFrames` CRC-8 bytes sit right after header
    for (int f = 0; f < numAudioFrames; ++f) {
        outSuperFrame[wr++] = calcCrc8Bytes(aus[static_cast<size_t>(f)].data(),
                                            aus[static_cast<size_t>(f)].size());
    }
    // Lower protected payload bytes
    for (int f = 0; f < numAudioFrames; ++f) {
        std::memcpy(outSuperFrame.data() + wr, aus[static_cast<size_t>(f)].data(), aus[static_cast<size_t>(f)].size());
        wr += aus[static_cast<size_t>(f)].size();
    }
    return true;
#else
    (void)monoPcm; (void)numSamples; (void)numAudioFrames; (void)targetBytes; (void)outSuperFrame;
    return false;
#endif
}

} // namespace Drm
} // namespace RTLSDR
