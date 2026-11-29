#pragma once

#include "DrmTables.hpp"
#include <cstdint>
#include <string>
#include <vector>

namespace RTLSDR {
namespace Drm {

// ============================================================================
// FAC Data (ETSI ES 201 980 Clause 6.3)
// ============================================================================

struct FacServiceInfo {
    bool valid = false;
    uint32_t serviceId = 0; // 24-bit
    int shortId = 0;        // 0..3
    bool audioCa = false;
    int language = 0;       // 0..15 (Table 18)
    bool isData = false;    // 0=Audio, 1=Data
    int descriptor = 0;     // 0..31 (Programme type or App ID)
    bool dataCa = false;
};

struct FacData {
    bool crcOk = false;
    bool enhancementLayer = false;
    int identity = 0;         // 0=first(AFS valid), 1=mid, 2=last, 3=first(AFS invalid)
    bool rmFlag = false;      // 0=Modes A-D, 1=Mode E
    int specOcc = 3;          // 0..5 (A-D) or 0 (E)
    bool shortInterleaver = false; // RM=0: 0=Long(2s), 1=Short(400ms)
    int mscMode = 3;          // RM=0: 0=64QAM, 3=16QAM; RM=1: 0=16QAM, 3=4QAM
    int sdcMode = 1;          // RM=0: 0=16QAM, 1=4QAM;  RM=1: 0=4QAM(0.5), 1=4QAM(0.25)
    int numAudioServices = 1;
    int numDataServices = 0;
    int reconfigIndex = 0;
    bool toggleFlag = false;  // Mode E frame disambiguator
    FacServiceInfo service[2];
    int numServicesInFac = 1;
};

bool parseFacBits(Mode m, const std::vector<uint8_t>& bits, FacData& out);
std::vector<uint8_t> buildFacBits(Mode m, const FacData& fac);

// ============================================================================
// SDC Data (ETSI ES 201 980 Clause 6.4)
// ============================================================================

struct SdcStreamDesc {
    int bytesPartA = 0;
    int bytesPartB = 0;
};

struct SdcAudioInfo {
    bool valid = false;
    int shortId = 0;
    int streamId = 0;
    int audioCoding = 0;      // 0=AAC, 3=xHE-AAC
    bool sbrFlag = false;
    int audioMode = 0;        // 0=Mono, 1=PS (AAC), 2=Stereo
    int samplingRateIdx = 3;
    int sampleRateHz = 24000;
    bool textFlag = false;
    bool enhancementFlag = false;
    int coderField = 0;       // 5 bits (MPEG Surround + rfa; 0x1F = internal AAC-LC raw test)
    // Exact raw bytes starting at `audioCoding` (2-byte header + optional xHEAACStaticConfig)
    // suitable for direct passing to fdk-aac `aacDecoder_ConfigRaw(TT_DRM)`!
    std::vector<uint8_t> rawSdcConfig;
};

struct SdcServiceMeta {
    bool hasLabel = false;
    std::string label;
    std::string isoLanguage;
    std::string isoCountry;
};

struct SdcData {
    bool crcOk = false;
    int afsIndex = 0;

    // Entity Type 0 (Multiplex Description)
    bool hasMuxDesc = false;
    int protLevelA = 0;
    int protLevelB = 0;
    int numStreams = 0;
    SdcStreamDesc streams[4];

    // Entity Type 1 & 12 (Labels & Language/Country per Short ID 0..3)
    SdcServiceMeta services[4];

    // Entity Type 8 (Time and Date)
    bool hasTime = false;
    int year = 0, month = 0, day = 0, hour = 0, minute = 0;
    std::string utcTimeStr;

    // Entity Type 9 (Audio Information per Short ID 0..3)
    SdcAudioInfo audio[4];
};

bool parseSdcBits(Mode m, int specOcc, int sdcMode, const std::vector<uint8_t>& bits, SdcData& out);
std::vector<uint8_t> buildSdcBits(Mode m, int specOcc, int sdcMode, const SdcData& sdc);

// ============================================================================
// Text Message Application (ETSI ES 201 980 Clause 6.5)
// ============================================================================

class DrmTextDecoder {
public:
    void reset();
    // Feed the last 4 bytes of an audio stream logical frame
    void feed4Bytes(const uint8_t bytes[4]);
    std::string getText() const { return currentText_; }

private:
    void finalizeSegment();

    bool inSegment_ = false;
    std::vector<uint8_t> segBuf_;
    int expectedLen_ = 0;
    int lastToggle_ = -1;
    std::string segments_[8];
    bool segReceived_[8] = {};
    int lastSegIdx_ = -1;
    std::string currentText_;
};

// Build 4-byte chunks for a UTF-8 text message (for test generator)
std::vector<uint8_t> encodeTextMessageStream(const std::string& text, bool toggleBit = false);

// ============================================================================
// Audio Superframe Demuxer + Fraunhofer FDK-AAC Decoder (xHE-AAC & DRM HE-AAC)
// ============================================================================

struct AudioDecodeStats {
    bool decoderReady = false;
    bool decodingAudio = false;
    int codecSampleRateHz = 0;
    int codecChannels = 0;
    uint32_t auDecoded = 0;
    uint32_t auCrcErrors = 0;
    std::string codecDescription;
};

class DrmAudioDecoder {
public:
    DrmAudioDecoder();
    ~DrmAudioDecoder();

    DrmAudioDecoder(const DrmAudioDecoder&) = delete;
    DrmAudioDecoder& operator=(const DrmAudioDecoder&) = delete;

    void reset();
    bool configure(Mode mode, const SdcAudioInfo& audioInfo);

    // Feed one decoded audio logical frame (Part A bytes + Part B bytes; text bytes already stripped if textFlag).
    // Decoded audio is resampled to 48000 Hz mono float PCM and appended to `outPcm48k`.
    bool decodeLogicalFrame(const uint8_t* partA, size_t lenA,
                            const uint8_t* partB, size_t lenB,
                            std::vector<float>& outPcm48k);

    AudioDecodeStats getStats() const { return stats_; }

    // Validate raw SDC Entity Type 9 config with FDK-AAC TT_DRM parser (for diagnostics/tests)
    static bool testDrmSdcConfig(const std::vector<uint8_t>& rawSdcConfig);

private:
    void closeHandle();
    bool decodeAacSuperFrame(const uint8_t* partA, size_t lenA,
                             const uint8_t* partB, size_t lenB,
                             std::vector<float>& outPcm48k);
    bool decodeXheAacSuperFrame(const uint8_t* data, size_t len,
                                std::vector<float>& outPcm48k);
    bool decodeAccessUnit(const uint8_t* auBytes, size_t auLen,
                          bool conceal, std::vector<float>& outPcm48k);
    void resampleTo48k(const int16_t* pcmIn, int numFrames, int channels,
                       int inRateHz, std::vector<float>& outPcm48k);

    void* handle_ = nullptr; // HANDLE_AACDECODER
    Mode mode_ = Mode::B;
    SdcAudioInfo audioInfo_;
    bool isRawMp4Test_ = false;
    std::vector<uint8_t> lastRawConfig_;

    // Mode E audio superframes span 2 logical frames (Clause 5.2, Figure 3)
    std::vector<uint8_t> modeEPartA_;
    std::vector<uint8_t> modeEPartB_;
    bool modeEHasFirstHalf_ = false;

    // xHE-AAC cross-superframe payload reassembly buffer
    std::vector<uint8_t> xhePayloadBuf_;
    bool xheSynced_ = false;

    // Resampler state
    double resampPos_ = 0.0;
    float resampPrev_ = 0.0f;

    AudioDecodeStats stats_;
};

// Helper for TestSignalGenerator: encode 400 ms (or 200 ms for Mode E) of mono float audio @ 24 kHz
// into a valid DRM audio superframe using vendored FDK-AAC encoder (10 x 960-sample AAC-LC frames)!
class DrmTestAudioEncoder {
public:
    DrmTestAudioEncoder();
    ~DrmTestAudioEncoder();

    bool init(int sampleRateHz, int bitrateBps, int targetSuperFrameBytes);
    // Encode `numFrames * 960` samples (e.g. 9600 samples @ 24 kHz = 400 ms) into a fixed-size superframe
    bool encodeSuperFrame(const float* monoPcm, size_t numSamples,
                          int numAudioFrames, int targetBytes,
                          std::vector<uint8_t>& outSuperFrame);

private:
    void close();
    void* encHandle_ = nullptr; // HANDLE_AACENCODER
    int sampleRateHz_ = 24000;
    int bitrateBps_ = 12000;
};

} // namespace Drm
} // namespace RTLSDR
