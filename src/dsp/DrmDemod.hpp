#pragma once

#include "Fft.hpp"
#include "drm/DrmTables.hpp"
#include "drm/DrmFec.hpp"
#include "drm/DrmChannels.hpp"
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <complex>
#include <mutex>
#include <string>
#include <vector>

namespace RTLSDR {

enum class DrmStandard {
    DRM30   = 0, // LW / MW / Shortwave (150 kHz - 30 MHz, 4.5 - 20 kHz BW)
    DRMPlus = 1  // VHF Band I / II / III (30 - 230 MHz, 96 kHz BW, Mode E)
};

enum class DrmRobustnessMode {
    Auto  = 0,
    ModeA = 1, // DRM30 Groundwave (Tu=24ms, Tg=2.67ms)
    ModeB = 2, // DRM30 Typical SW (Tu=21.33ms, Tg=5.33ms)
    ModeC = 3, // DRM30 Multipath (Tu=14.67ms, Tg=5.33ms)
    ModeD = 4, // DRM30 Severe NVIS (Tu=9.33ms, Tg=7.33ms)
    ModeE = 5  // DRM+ VHF (Tu=2.25ms, Tg=0.25ms, 96 kHz BW)
};

enum class DrmAudioMode {
    NativeDrmAudio  = 0, // Built-in ETSI ES 201 980 + Fraunhofer FDK-AAC (xHE-AAC / HE-AAC)
    If12kHzForDream = 1, // 12 kHz real IF carrier @ 48 kHz PCM (for external Dream DRM / VB-Cable)
    MonitorBaseband = 2  // Direct AM envelope baseband monitor on speakers
};

enum class DrmRegion {
    MiddleEast  = 0, // MENA (Middle East & North Africa)
    Europe      = 1,
    AsiaPacific = 2,
    Americas    = 3,
    DrmPlusVhf  = 4,
    AllRegions  = 5
};

struct DrmPreset {
    const char* name;
    const char* bandLabel;
    const char* site;
    const char* powerKw;
    const char* notes;
    uint32_t freqHz;
    DrmStandard standard;
    DrmRegion region;
    float bandwidthKhz;
};

struct DrmScanEntry {
    std::string label;
    uint32_t freqHz = 0;
    DrmStandard standard = DrmStandard::DRM30;
    float rssiDbfs = -120.0f;
    float cpCorrelation = 0.0f;
    float snrDb = 0.0f;
    DrmRobustnessMode detectedMode = DrmRobustnessMode::Auto;
    bool ofdmLocked = false;
    bool facValid = false;
    std::string decodedLabel;
};

struct DrmServiceEntry {
    int shortId = 0;
    int streamId = 0;
    uint32_t serviceId = 0;
    bool isData = false;
    std::string label;
    std::string language;
    std::string programType;
    std::string audioCodec;
    float bitrateKbps = 0.0f;
};

struct DrmConfig {
    DrmStandard standard = DrmStandard::DRM30;
    DrmRobustnessMode mode = DrmRobustnessMode::Auto;
    float bandwidthKhz = 10.0f; // 4.5, 5, 9, 10, 18, 20 kHz (DRM30) or 96 kHz (DRM+)
    double fineOffsetHz = 0.0;  // Fine frequency offset trim (-5000 .. +5000 Hz)
    bool autoAfc = true;
    bool invertIq = false;      // Conjugate I/Q (needed for RTL-SDR V3 Q-ADC Direct Sampling above 14.4 MHz)
    DrmAudioMode audioMode = DrmAudioMode::NativeDrmAudio;
    int selectedServiceIndex = 0; // Active service Short ID (0..3)
    bool audioEnabled = true;     // Enabled by default (silent while searching; plays immediately on lock)
    float volume = 0.80f;
};

struct DrmStats {
    bool timeSyncLocked = false;
    bool freqSyncLocked = false;
    bool frameSyncLocked = false;
    bool ofdmLocked = false;
    bool facValid = false;
    bool sdcValid = false;
    bool mscDecoded = false;
    bool audioDecoding = false;

    DrmRobustnessMode detectedMode = DrmRobustnessMode::ModeB;
    int detectedSpecOcc = 3;
    float cpCorrelation = 0.0f;
    float rssiDbfs = -120.0f;
    float shoulderDb = 0.0f;    // In-band vs out-of-band power (real DRM30 mesa is +6..+25 dB; pure noise ~0 dB)
    float snrDb = 0.0f;
    float cfoHz = 0.0f;
    float bandwidthKhz = 10.0f;
    int activeCarriers = 206;
    uint32_t tunedFreqHz = 6095000;

    uint32_t framesSynced = 0;
    uint32_t facCrcOkCount = 0;
    uint32_t facCrcFailCount = 0;
    uint32_t sdcCrcOkCount = 0;
    uint32_t mscFramesDecoded = 0;
    uint32_t audioFramesDecoded = 0;
    uint32_t audioCrcErrors = 0;

    std::string modeName = "Searching...";
    std::string mscModulation = "---";
    std::string sdcModulation = "---";
    std::string audioCodec = "---";
    std::string interleaver = "---";
    std::string serviceLabel = "(Searching DRM...)";
    std::string textMessage;
    std::string utcTime;
    float streamBitrateKbps = 0.0f;
    std::vector<DrmServiceEntry> services;
};

struct DrmSnapshot {
    std::vector<float> specFreqKhz;   // -24..+24 kHz (DRM30) or -96..+96 kHz (DRM+)
    std::vector<float> specPowerDbfs;
    std::vector<float> cpCorrMetric;  // Guard-interval correlation across modes A/B/C/D/E
    std::vector<float> constI;        // Equalized QAM constellation I (MSC/FAC)
    std::vector<float> constQ;        // Equalized QAM constellation Q
    std::vector<float> ifAudioWave;   // Decoded audio / 12 kHz-IF oscilloscope
    DrmStats stats;
};

class DrmDemod {
public:
    DrmDemod();
    ~DrmDemod() = default;

    static const std::vector<DrmPreset>& getPresets();
    static const char* modeToString(DrmRobustnessMode m);
    static const char* regionToString(DrmRegion r);

    void setConfig(const DrmConfig& cfg);
    DrmConfig getConfig() const;

    void reset();
    void processIqBytes(const uint8_t* iqData, size_t length, double centerFreqHz, double sampleRateHz);

    void getSnapshot(DrmSnapshot& out) const;
    DrmStats getStats() const;

    // 48 kHz mono float PCM (native decoded DRM audio, 12 kHz-IF for Dream, or AM monitor)
    size_t getAudioSamples(float* dest, size_t maxSamples);

    // DRM Preset Scanner
    void startPresetScan(DrmStandard stdFilter, DrmRegion regionFilter = DrmRegion::AllRegions);
    void stopPresetScan();
    bool isScanning() const;
    float getScanProgress() const;
    bool pollScanTune(uint32_t& outFreqHz, DrmStandard& outStd, float& outBwKhz);
    void notifyScanTuned();
    std::vector<DrmScanEntry> getScanResults() const;

private:
    void performDspReset();
    void pushAudioSample(float pcm);
    void pushAudioBlock(const std::vector<float>& pcm48k, float volume, bool enabled);

    // Baseband OFDM pipeline (runs at exact nominal 48 kHz or 192 kHz)
    void processBasebandBuffer(double bbRate, double centerFreqHz, const DrmConfig& cfg);
    bool acquireSymbolAndMode(const DrmConfig& cfg, double bbRate,
                              Drm::Mode& outMode, int& outSymStart,
                              float& outCorr, float& outFracCfo,
                              std::vector<float>& outModeScores);
    void extractSymbolSpectrum(const std::complex<float>* samples, int tu,
                               int kMin, int kMax, int intBinShift,
                               std::vector<std::complex<float>>& outBins);
    int estimateIntegerCfo(Drm::Mode m, const std::vector<std::vector<std::complex<float>>>& rawSyms,
                           int kMinSearch, int kMaxSearch);
    int detectFrameStartSymbol(Drm::Mode m, const std::vector<std::vector<std::complex<float>>>& syms,
                               int kMin, int kMax, float& outScore);
    void processTransmissionFrame(Drm::Mode m, int specOcc,
                                  const std::vector<std::vector<std::complex<float>>>& frameSyms,
                                  int kMin, int kMax,
                                  double centerFreqHz, const DrmConfig& cfg);
    void equalizeFrame(const Drm::FrameCellMap& cellMap,
                       const std::vector<std::vector<std::complex<float>>>& rawFrame,
                       int kMin, int kMax,
                       std::vector<std::vector<std::complex<float>>>& eqFrame,
                       std::vector<std::vector<float>>& csiFrame,
                       float& outSnrDb,
                       float& outTimingErrSamples,
                       float& outFreqErrHz);
    void processSuperFrameMsc(Drm::Mode m, int specOcc, const DrmConfig& cfg);
    void updateSnapshotMetrics(double bbRate, double centerFreqHz, float rssiDbfs,
                               const std::vector<float>& modeScores, const DrmConfig& cfg);

    DrmConfig config_;
    mutable std::mutex configMutex_;
    std::atomic<bool> pendingReset_{false};
    std::atomic<bool> pendingAudioReset_{false};

    FastFft specFft_;  // 512-pt baseband spectrum FFT
    FastFft fft1024_;  // 1024-pt radix-2 FFT for Mode B

    // Front-end NCO + boxcar CIC decimator + biquad LPF + fractional linear resampler
    double ncoPhase_ = 0.0;
    double afcOffsetHz_ = 0.0;
    std::complex<float> cicAccum_{0.0f, 0.0f};
    int cicCount_ = 0;
    // 2-stage cascaded IIR anti-alias filter at intermediate rate + DC blocker + 31-tap sharp channel FIR
    float lpf1I_ = 0.0f, lpf1Q_ = 0.0f;
    float lpf2I_ = 0.0f, lpf2Q_ = 0.0f;
    std::complex<float> resampPrev_{0.0f, 0.0f};
    double resampPos_ = 0.0;
    std::complex<float> dcMean_{0.0f, 0.0f};
    static constexpr int kChanFirTaps = 31;
    std::vector<float> chanFirCoeffs_;
    std::vector<std::complex<float>> chanFirDelay_;
    int chanFirIdx_ = 0;
    float chanFirLastCutoffNorm_ = -1.0f;
    void updateChannelFir(float cutoffNorm);

    // 12 kHz-IF & AM monitor state
    double if12kPhase_ = 0.0;
    double audioDecimAccum_ = 0.0;
    float amDcPrevIn_ = 0.0f;
    float amDcPrevOut_ = 0.0f;

    // Nominal-rate baseband sample FIFO (48 kHz for DRM30, 192 kHz for DRM+)
    std::vector<std::complex<float>> bbBuf_;
    std::vector<std::complex<float>> specPreFirBuf_; // Unfiltered +/-24 kHz (or +/-96 kHz) ring for true RF spectrum
    std::vector<float> avgSpec_;
    float lastShoulderDb_ = 0.0f;

    // OFDM Receiver Synchronization & Frame Buffer State
    bool modeLocked_ = false;
    Drm::Mode lockedMode_ = Drm::Mode::B;
    int lockedSpecOcc_ = 3;
    int intBinOffset_ = 0;
    double fineTimingPhase_ = 0.0;
    float lastCpCorr_ = 0.0f;
    std::vector<float> lastModeScores_;

    bool frameSyncLocked_ = false;
    int symbolsSinceFrameStart_ = 0;
    int symKMin_ = -114;
    int symKMax_ = 114;
    std::vector<std::vector<std::complex<float>>> symFifo_; // demodulated symbols waiting for frame alignment
    int badFacStreak_ = 0;

    // Decoded Logical Channel State
    Drm::FacData lastFac_;
    bool hasFac_ = false;
    Drm::SdcData lastSdc_;
    bool hasSdc_ = false;
    Drm::FacServiceInfo facServices_[4];

    // Superframe MSC cell collector (collects frame 0 .. M_TF-1)
    bool collectingSuperFrame_ = false;
    int expectedSuperFrameIdx_ = 0;
    std::vector<std::complex<float>> sfMscCells_;
    std::vector<float> sfMscCsi_;
    Drm::MscCellDeinterleaver mscDeinterleaver_;
    Drm::DrmTextDecoder textDecoder_;
    Drm::DrmAudioDecoder audioDecoder_;

    // Telemetry counters
    uint32_t framesSynced_ = 0;
    uint32_t facOkCount_ = 0;
    uint32_t facFailCount_ = 0;
    uint32_t sdcOkCount_ = 0;
    uint32_t mscDecodedCount_ = 0;
    float lastSnrDb_ = 0.0f;
    std::vector<float> lastConstI_;
    std::vector<float> lastConstQ_;

    mutable std::mutex dataMutex_;
    DrmSnapshot snapshot_;

    // Audio ring buffer & oscilloscope waveform
    std::vector<float> audioRing_;
    size_t audioWriteIdx_ = 0;
    size_t audioReadIdx_ = 0;
    std::vector<float> ifWave_;
    size_t ifWaveIdx_ = 0;
    mutable std::mutex audioMutex_;

    // Preset scanner state
    mutable std::mutex scanMutex_;
    bool scanning_ = false;
    DrmStandard scanFilter_ = DrmStandard::DRM30;
    std::vector<size_t> scanQueue_;
    int scanPos_ = 0;
    int scanFramesOnChannel_ = 0;
    std::vector<DrmScanEntry> scanResults_;
};

} // namespace RTLSDR
