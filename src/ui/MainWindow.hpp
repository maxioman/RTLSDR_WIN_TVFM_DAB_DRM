#pragma once

#include "sdr/ISdrDevice.hpp"
#include "sdr/RtlTcpClient.hpp"
#include "sdr/RtlUsbDevice.hpp"
#include "sdr/TestSignalGenerator.hpp"
#include "dsp/SpectrumEngine.hpp"
#include "dsp/SpectrumSweepEngine.hpp"
#include "dsp/AnalogTvDemod.hpp"
#include "dsp/AmFmDemod.hpp"
#include "dsp/DabDemod.hpp"
#include "dsp/DrmDemod.hpp"
#include "audio/AudioOutput.hpp"

#include <atomic>
#include <memory>
#include <string>
#include <vector>

namespace RTLSDR {

enum class ActiveTab {
    AnalogTv    = 0,
    Spectrum    = 1,
    AmFmSweep   = 2,
    DabPlus     = 3,
    Drm         = 4,
    Diagnostics = 5
};

class MainWindow {
public:
    MainWindow();
    ~MainWindow();

    void render();

private:
    void renderTopBar();
    void renderAnalogTvTab();
    void renderSpectrumTab();
    void renderAmFmSweepTab();
    void renderDabPlusTab();
    void renderDrmTab();
    void renderDiagnosticsTab();

    void handleSdrSamples(const uint8_t* data, size_t length);
    void connectDevice();
    void disconnectDevice();
    void tuneToFrequency(uint32_t freqHz);
    void applySampleRateIndex(int idx);
    void pumpAudio();
    void refreshAudioDevices();

    // SDR & DSP Subsystems
    SdrConfig config_;
    std::unique_ptr<ISdrDevice> sdrDevice_;
    SpectrumEngine spectrumEngine_;
    SpectrumSweepEngine sweepEngine_;
    AnalogTvDemod tvDemod_;
    AmFmDemod amFmDemod_;
    DabDemod dabDemod_;
    DrmDemod drmDemod_;
    AudioOutput audioOutput_;

    std::atomic<int> activeTab_{0};

    // UI State
    int selectedSource_ = 2; // Default to Synthetic RF Generator on startup so app works immediately offline
    char hostInput_[64] = "127.0.0.1";
    int portInput_ = 1234;
    int usbDeviceIdx_ = 0;
    double centerFreqMHz_ = 175.250; // CH E5 PAL Video Carrier
    int sampleRateIdx_ = 2;          // 2.4 MSPS
    int gainTenthsDb_ = 250;         // 25.0 dB
    bool tunerAgc_ = false;
    bool rtlAgc_ = false;
    int freqCorrPpm_ = 0;
    int directSamplingMode_ = 0;     // 0: Off, 1: I-ADC, 2: Q-ADC (HF / DRM30)
    double upconverterMHz_ = 0.0;    // 0, 120 (SpyVerter), 125 (Ham It Up)
    bool biasTee_ = false;
    int uhfStartChannel_ = 20;

    // Pattern Generator controls (Synthetic RF Source)
    int selectedPatternType_ = 0;
    char customImagePath_[512] = "test_pattern.bmp";
    float rfNoiseLevel_ = 0.04f;
    std::string customImageStatus_ = "Ready to load: test_pattern.bmp";

    // OpenGL Textures for TV and Waterfalls
    unsigned int tvTextureId_ = 0;
    int tvTexWidth_ = 0;
    int tvTexHeight_ = 0;

    unsigned int waterfallTextureId_ = 0;
    size_t waterfallTexWidth_ = 0;
    size_t waterfallTexHeight_ = 0;

    unsigned int sweepWaterfallTextureId_ = 0;
    size_t sweepWaterfallTexWidth_ = 0;
    size_t sweepWaterfallTexHeight_ = 0;

    // AM/FM Sweep & Demodulator UI state
    double sweepStartMHz_ = 88.0;
    double sweepStopMHz_ = 108.0;
    int sweepDwellMs_ = 65;
    int sweepPaletteIdx_ = 0;
    double demodTargetFreqMHz_ = 98.0;

    // DAB+ UI state
    int dabBandIdx_ = 0;        // 0: Band III, 1: L-Band
    int dabChannelIdx_ = 0;     // Default 5A (174.928 MHz)

    // DRM UI state
    double drmTargetFreqKhz_ = 9580.0; // Default DRM30 MENA (9580 kHz RRI)
    int drmBwIdx_ = 3;                 // 0:4.5, 1:5, 2:9, 3:10, 4:18, 5:20 kHz
    int drmUpconvPresetIdx_ = 0;       // 0: None/Direct, 1: SpyVerter +120M, 2: HamItUp +125M, 3: Custom
    int drmRegionIdx_ = 0;             // 0: Middle East / MENA (default), 1: Europe, 2: Asia-Pacific, 3: Americas, 4: DRM+ VHF, 5: All

    // Audio output device selection (supports routing DRM 12kHz-IF to VB-Cable on Windows)
    std::vector<AudioDeviceInfo> audioDevices_;
    int selectedAudioDeviceListIdx_ = 0;
    bool audioDeviceOpened_ = false;
};

} // namespace RTLSDR
