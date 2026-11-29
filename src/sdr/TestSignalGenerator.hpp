#pragma once

#include "ISdrDevice.hpp"
#include <thread>
#include <atomic>
#include <mutex>
#include <vector>
#include <complex>

namespace RTLSDR {

enum class TestPatternType {
    PM5544_TESTCARD = 0,
    EBU_COLORBARS   = 1,
    CUSTOM_IMAGE    = 2
};

class TestSignalGenerator : public ISdrDevice {
public:
    TestSignalGenerator();
    ~TestSignalGenerator() override;

    bool open(const SdrConfig& config) override;
    void close() override;
    bool isRunning() const override { return isRunning_; }

    void setFrequency(uint32_t frequencyHz) override;
    void setSampleRate(uint32_t sampleRateHz) override;
    void setGain(int gainTenthsDb) override;
    void setTunerAgc(bool enable) override;
    void setRtlAgc(bool enable) override;
    void setFrequencyCorrection(int ppm) override;
    void setDirectSampling(int mode) override;

    void setCallback(SamplesCallback cb) override { callback_ = cb; }
    SdrStats getStats() const override;

    // Pattern & Image transmission controls
    void setPatternType(TestPatternType type);
    TestPatternType getPatternType() const;

    bool loadCustomImage(const std::string& filePath);
    std::string getLoadedImageInfo() const;

    void setNoiseLevel(float noisePct);
    float getNoiseLevel() const;

private:
    void generatorThreadLoop();
    void initPM5544Testcard();
    void initDabModeIFrame();
    void initDrmOfdmFrames();

    std::atomic<bool> isRunning_{false};
    std::atomic<bool> shouldStop_{false};
    std::thread workerThread_;

    SdrConfig config_;
    mutable std::mutex configMutex_;
    mutable std::mutex statsMutex_;
    SdrStats stats_;

    SamplesCallback callback_;
    uint64_t sampleIndex_ = 0;

    std::atomic<TestPatternType> patternType_{TestPatternType::PM5544_TESTCARD};
    std::atomic<float> noiseLevel_{0.04f};

    // Analog TV image buffers
    std::vector<uint8_t> pm5544Image_;
    int pm5544Width_ = 768;
    int pm5544Height_ = 576;

    std::mutex customImageMutex_;
    std::vector<uint8_t> customImage_;
    int customWidth_ = 0;
    int customHeight_ = 0;
    std::string customImageInfo_ = "No custom image loaded";

    // Pre-synthesized DAB+ Mode I frame @ 2.048 MSPS (Null + PRS + 24 DQPSK symbols)
    std::vector<std::complex<float>> dabFrame2048_;
    double dabPlayPos_ = 0.0;

    // Pre-synthesized DRM30 Mode B (10 kHz @ 48 kHz) & DRM+ Mode E (96 kHz @ 192 kHz)
    std::vector<std::complex<float>> drm30Frame48k_;
    std::vector<std::complex<float>> drmPlusFrame192k_;
    double drmPlayPos_ = 0.0;
};

} // namespace RTLSDR
