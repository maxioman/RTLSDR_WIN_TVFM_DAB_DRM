#pragma once

#include "Fft.hpp"
#include <cstddef>
#include <cstdint>
#include <complex>
#include <mutex>
#include <string>
#include <vector>

namespace RTLSDR {

enum class DabBand {
    BandIII = 0, // VHF 174.928 - 239.200 MHz (5A - 13F)
    LBand   = 1  // L-Band 1452.960 - 1490.624 MHz (LA - LW)
};

struct DabChannel {
    const char* name;
    uint32_t freqHz;
    DabBand band;
};

struct DabServiceInfo {
    uint16_t serviceId = 0;
    uint8_t subchannelId = 0;
    std::string label;
    int bitrateKbps = 96;
    std::string codec = "DAB+ (HE-AAC v2)";
    std::string protection = "EEP 3-A";
    std::string programType = "Pop Music";
};

struct DabScanEntry {
    int channelIndex = 0;
    std::string channelName;
    uint32_t freqHz = 0;
    float rssiDbfs = -120.0f;
    float shoulderDb = 0.0f;
    float snrDb = 0.0f;
    bool signalDetected = false;
    bool ofdmLocked = false;
    std::string ensembleLabel;
};

struct DabConfig {
    int channelIndex = 0;        // Index into Band III or L-Band table
    DabBand band = DabBand::BandIII;
    float fineOffsetHz = 0.0f;   // Manual fine frequency trim (-50 kHz .. +50 kHz)
    bool autoAfc = true;         // Automatic carrier frequency tracking
    int selectedServiceIdx = 0;
    bool audioEnabled = false;
    float volume = 0.6f;
};

struct DabStats {
    bool nullSyncLocked = false;
    bool prsLocked = false;
    bool ofdmLocked = false;
    float rssiDbfs = -120.0f;
    float shoulderDb = 0.0f;     // In-band power vs out-of-band shoulder (dB)
    float nullDepthDb = 0.0f;    // Null symbol dip depth (dB)
    float snrDb = 0.0f;          // DQPSK MER / SNR (dB)
    float cfoHz = 0.0f;          // Estimated carrier frequency offset (Hz)
    float sampleRateHz = 2048000.0f;
    uint32_t tunedFreqHz = 174928000;
    uint32_t framesSynced = 0;
    std::string channelName = "5A";
    std::string ensembleLabel = "(Searching...)";
    uint16_t ensembleId = 0;
    std::vector<DabServiceInfo> services;
};

struct DabSnapshot {
    std::vector<float> specFreqKhz;     // -1024 .. +1024 kHz
    std::vector<float> specPowerDbfs;   // Averaged channel power spectrum
    std::vector<float> envTrace;        // Time-domain frame envelope (shows Null symbol dip)
    std::vector<float> cirDelayUs;      // Channel Impulse Response delay axis (us)
    std::vector<float> cirMagDb;        // CIR magnitude (dB)
    std::vector<float> constI;          // DQPSK constellation I
    std::vector<float> constQ;          // DQPSK constellation Q
    DabStats stats;
};

class DabDemod {
public:
    DabDemod();
    ~DabDemod() = default;

    // ETSI EN 300 401 channel tables
    static const std::vector<DabChannel>& getBandIIIChannels();
    static const std::vector<DabChannel>& getLBandChannels();
    static const std::vector<DabChannel>& getChannels(DabBand band);
    static int findChannelByFreq(uint32_t freqHz, DabBand& outBand);

    void setConfig(const DabConfig& cfg);
    DabConfig getConfig() const;

    void reset();
    void processIqBytes(const uint8_t* iqData, size_t length, double centerFreqHz, double sampleRateHz);

    void getSnapshot(DabSnapshot& out) const;
    DabStats getStats() const;

    // Audio preview monitor (for synthetic / FIC-linked test services)
    size_t getAudioSamples(float* dest, size_t maxSamples);

    // Band III / L-Band Auto-Scanner
    void startBandScan(DabBand band);
    void stopBandScan();
    bool isScanning() const;
    float getScanProgress() const;
    bool pollScanTune(uint32_t& outFreqHz, int& outChanIdx);
    void notifyScanTuned();
    std::vector<DabScanEntry> getScanResults() const;

    // Shared ETSI Mode I Phase Reference Symbol frequency-domain vector (2048 bins)
    static const std::vector<std::complex<float>>& getModeIPrsFreq();

private:
    void analyzeFrame(const std::vector<std::complex<float>>& frame2048);
    void updateEnsembleMetadata(uint32_t centerFreqHz, bool locked, float snrDb);
    void generateAudioBlock(size_t count);

    static constexpr double kDabSampleRate = 2048000.0;
    static constexpr size_t kFftSize = 2048;
    static constexpr size_t kGuardLen = 504;
    static constexpr size_t kSymLen = 2552;   // 2048 + 504
    static constexpr size_t kNullLen = 2656;
    static constexpr size_t kActiveCarriers = 1536; // -768..-1, +1..+768

    DabConfig config_;
    mutable std::mutex configMutex_;

    FastFft fft2048_;

    // Resampler & NCO state
    double ncoPhase_ = 0.0;
    double resampPos_ = 0.0;
    std::complex<float> prevSample_{0.0f, 0.0f};
    double afcOffsetHz_ = 0.0;

    // Frame ring / capture buffer at 2.048 MSPS
    std::vector<std::complex<float>> iqBuf_;
    std::vector<float> envHistory_;

    // Averaged spectrum
    std::vector<float> avgSpec_;

    // Latest snapshot data
    mutable std::mutex dataMutex_;
    DabSnapshot snapshot_;

    // Audio output ring buffer (48 kHz mono float)
    std::vector<float> audioRing_;
    size_t audioWriteIdx_ = 0;
    size_t audioReadIdx_ = 0;
    double audioPhase_ = 0.0;
    mutable std::mutex audioMutex_;

    // Auto-scanner state
    mutable std::mutex scanMutex_;
    bool scanning_ = false;
    DabBand scanBand_ = DabBand::BandIII;
    int scanIndex_ = 0;
    int scanFramesOnChannel_ = 0;
    std::vector<DabScanEntry> scanResults_;
};

} // namespace RTLSDR
