#include "MainWindow.hpp"
#include <imgui.h>
#include <implot.h>

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <GL/gl.h>
#ifndef GL_CLAMP_TO_EDGE
#define GL_CLAMP_TO_EDGE 0x812F
#endif
#elif defined(__APPLE__)
#define GL_SILENCE_DEPRECATION
#include <OpenGL/gl3.h>
#else
#include <GL/gl.h>
#endif

#include <cmath>
#include <algorithm>
#include <cstdio>
#include <ctime>
#include <iomanip>
#include <sstream>
#include <iostream>

namespace RTLSDR {

static const uint32_t kSampleRates[] = { 1024000, 2048000, 2400000, 2560000, 2880000, 3200000 };

MainWindow::MainWindow()
    : spectrumEngine_(1024, 256)
    , sweepEngine_(1024, 180)
{
    refreshAudioDevices();

    // Start in Synthetic RF Generator mode so all tabs work immediately offline
    selectedSource_ = 2;
    sdrDevice_ = std::make_unique<TestSignalGenerator>();
    sdrDevice_->setCallback([this](const uint8_t* data, size_t len) {
        handleSdrSamples(data, len);
    });

    config_.sourceType = SdrSourceType::TestGenerator;
    config_.frequencyHz = 175250000; // 175.25 MHz (VHF CH E5 PAL Video Carrier)
    config_.sampleRateHz = 2400000;  // 2.4 MSPS
    sdrDevice_->open(config_);
}

MainWindow::~MainWindow() {
    sweepEngine_.stopSweep();
    dabDemod_.stopBandScan();
    drmDemod_.stopPresetScan();
    audioOutput_.close();
    disconnectDevice();
    if (tvTextureId_ != 0) {
        glDeleteTextures(1, &tvTextureId_);
        tvTextureId_ = 0;
    }
    if (waterfallTextureId_ != 0) {
        glDeleteTextures(1, &waterfallTextureId_);
        waterfallTextureId_ = 0;
    }
    if (sweepWaterfallTextureId_ != 0) {
        glDeleteTextures(1, &sweepWaterfallTextureId_);
        sweepWaterfallTextureId_ = 0;
    }
}

void MainWindow::refreshAudioDevices() {
    audioDevices_ = AudioOutput::enumerateDevices();
    if (selectedAudioDeviceListIdx_ >= static_cast<int>(audioDevices_.size())) {
        selectedAudioDeviceListIdx_ = 0;
    }
}

void MainWindow::handleSdrSamples(const uint8_t* data, size_t length) {
    double centerHz = static_cast<double>(config_.frequencyHz);
    double sRateHz = static_cast<double>(config_.sampleRateHz);
    ActiveTab tab = static_cast<ActiveTab>(activeTab_.load());

    spectrumEngine_.pushIqBytes(data, length, centerHz, sRateHz);

    if (sweepEngine_.isActive()) {
        sweepEngine_.pushIqBytes(data, length, centerHz, sRateHz);
        return;
    }

    if (tab == ActiveTab::DabPlus || dabDemod_.isScanning()) {
        dabDemod_.processIqBytes(data, length, centerHz, sRateHz);
    } else if (tab == ActiveTab::Drm || drmDemod_.isScanning()) {
        drmDemod_.processIqBytes(data, length, centerHz, sRateHz);
    } else if (tab == ActiveTab::AmFmSweep) {
        amFmDemod_.processIqBytes(data, length, centerHz, sRateHz);
    } else if (tab == ActiveTab::AnalogTv) {
        tvDemod_.processIqBytes(data, length);
    } else {
        // Spectrum / Diagnostics: keep AM/FM demod alive if user enabled audio
        if (amFmDemod_.getConfig().audioEnabled) {
            amFmDemod_.processIqBytes(data, length, centerHz, sRateHz);
        } else if (dabDemod_.getConfig().audioEnabled) {
            dabDemod_.processIqBytes(data, length, centerHz, sRateHz);
        } else if (drmDemod_.getConfig().audioEnabled) {
            drmDemod_.processIqBytes(data, length, centerHz, sRateHz);
        }
    }
}

void MainWindow::connectDevice() {
    disconnectDevice();

    config_.sourceType = static_cast<SdrSourceType>(selectedSource_);
    config_.remoteHost = hostInput_;
    config_.remotePort = static_cast<uint16_t>(portInput_);
    config_.deviceIndex = static_cast<uint32_t>(std::max(0, usbDeviceIdx_));
    config_.frequencyHz = static_cast<uint32_t>(std::max(0.0, std::round(centerFreqMHz_ * 1e6)));
    config_.tunerGainTenthsDb = gainTenthsDb_;
    config_.tunerAgc = tunerAgc_;
    config_.rtlAgc = rtlAgc_;
    config_.frequencyCorrectionPpm = freqCorrPpm_;
    config_.directSampling = directSamplingMode_;
    config_.upconverterOffsetHz = static_cast<int64_t>(std::llround(upconverterMHz_ * 1e6));
    config_.biasTee = biasTee_;

    if (sampleRateIdx_ >= 0 && sampleRateIdx_ < 6) {
        config_.sampleRateHz = kSampleRates[sampleRateIdx_];
    }
    tvDemod_.setSampleRate(config_.sampleRateHz);

    if (selectedSource_ == 0) {
        sdrDevice_ = std::make_unique<RtlTcpClient>();
    } else if (selectedSource_ == 1) {
        sdrDevice_ = std::make_unique<RtlUsbDevice>();
    } else {
        auto gen = std::make_unique<TestSignalGenerator>();
        gen->setPatternType(static_cast<TestPatternType>(selectedPatternType_));
        gen->setNoiseLevel(rfNoiseLevel_);
        sdrDevice_ = std::move(gen);
    }

    sdrDevice_->setCallback([this](const uint8_t* data, size_t len) {
        handleSdrSamples(data, len);
    });

    sdrDevice_->open(config_);
    tvDemod_.clearFrame();
    dabDemod_.reset();
    drmDemod_.reset();
}

void MainWindow::disconnectDevice() {
    if (sdrDevice_) {
        sdrDevice_->close();
    }
}

void MainWindow::applySampleRateIndex(int idx) {
    if (idx < 0 || idx >= 6) return;
    sampleRateIdx_ = idx;
    config_.sampleRateHz = kSampleRates[idx];
    tvDemod_.setSampleRate(config_.sampleRateHz);
    if (sdrDevice_ && sdrDevice_->isRunning()) {
        sdrDevice_->setSampleRate(config_.sampleRateHz);
    }
    dabDemod_.reset();
    drmDemod_.reset();
}

void MainWindow::tuneToFrequency(uint32_t freqHz) {
    config_.frequencyHz = freqHz;
    centerFreqMHz_ = static_cast<double>(freqHz) / 1e6;
    demodTargetFreqMHz_ = centerFreqMHz_;
    if (freqHz < 30000000u) {
        drmTargetFreqKhz_ = static_cast<double>(freqHz) / 1000.0;
    }

    auto amCfg = amFmDemod_.getConfig();
    amCfg.channelOffsetHz = 0.0;
    amFmDemod_.setConfig(amCfg);

    tvDemod_.clearFrame();
    dabDemod_.reset();
    drmDemod_.reset();

    if (sdrDevice_ && sdrDevice_->isRunning()) {
        sdrDevice_->setFrequency(freqHz);
    }
}

void MainWindow::pumpAudio() {
    bool sweeping = sweepEngine_.isActive() || dabDemod_.isScanning() || drmDemod_.isScanning();
    ActiveTab tab = static_cast<ActiveTab>(activeTab_.load());

    bool wantDabAudio  = !sweeping && dabDemod_.getConfig().audioEnabled  && (tab == ActiveTab::DabPlus || !amFmDemod_.getConfig().audioEnabled);
    bool wantDrmAudio  = !sweeping && drmDemod_.getConfig().audioEnabled  && (tab == ActiveTab::Drm || (!wantDabAudio && !amFmDemod_.getConfig().audioEnabled));
    bool wantAmFmAudio = !sweeping && amFmDemod_.getConfig().audioEnabled && (tab == ActiveTab::AmFmSweep || (!wantDabAudio && !wantDrmAudio));
    bool wantTvAudio   = !sweeping && tvDemod_.getConfig().audioEnabled   && !wantAmFmAudio && !wantDabAudio && !wantDrmAudio;

    bool wantAny = wantDabAudio || wantDrmAudio || wantAmFmAudio || wantTvAudio;

    int targetDevId = -1;
    if (selectedAudioDeviceListIdx_ >= 0 && selectedAudioDeviceListIdx_ < static_cast<int>(audioDevices_.size())) {
        targetDevId = audioDevices_[static_cast<size_t>(selectedAudioDeviceListIdx_)].id;
    }

    if (wantAny) {
        if (!audioOutput_.isOpen() || audioOutput_.currentDeviceId() != targetDevId) {
            audioDeviceOpened_ = audioOutput_.open(48000, targetDevId);
        }
        if (audioOutput_.isOpen()) {
            float pcm[4096];
            size_t got = 0;
            if (wantDrmAudio)       got = drmDemod_.getAudioSamples(pcm, 4096);
            else if (wantDabAudio)  got = dabDemod_.getAudioSamples(pcm, 4096);
            else if (wantAmFmAudio) got = amFmDemod_.getAudioSamples(pcm, 4096);
            else if (wantTvAudio)   got = tvDemod_.getAudioSamples(pcm, 4096);

            if (got > 0) {
                audioOutput_.pushSamples(pcm, got);
            }
        }
    } else if (audioOutput_.isOpen()) {
        audioOutput_.close();
        audioDeviceOpened_ = false;
    }
}

void MainWindow::render() {
    // 1. Step wideband AM/FM sweep if active
    uint32_t nextSweepFreqHz = 0;
    if (sweepEngine_.pollNextTuneFreq(static_cast<double>(config_.sampleRateHz), nextSweepFreqHz)) {
        config_.frequencyHz = nextSweepFreqHz;
        centerFreqMHz_ = static_cast<double>(nextSweepFreqHz) / 1e6;
        if (sdrDevice_ && sdrDevice_->isRunning()) {
            sdrDevice_->setFrequency(nextSweepFreqHz);
        }
        sweepEngine_.notifyTuned(nextSweepFreqHz);
    }

    // 2. Step DAB+ band auto-scanner if active
    uint32_t nextDabFreq = 0;
    int nextDabIdx = 0;
    if (dabDemod_.pollScanTune(nextDabFreq, nextDabIdx)) {
        dabChannelIdx_ = nextDabIdx;
        config_.frequencyHz = nextDabFreq;
        centerFreqMHz_ = static_cast<double>(nextDabFreq) / 1e6;
        if (sdrDevice_ && sdrDevice_->isRunning()) {
            sdrDevice_->setFrequency(nextDabFreq);
        }
        dabDemod_.notifyScanTuned();
    }

    // 3. Step DRM preset scanner if active
    uint32_t nextDrmFreq = 0;
    DrmStandard nextDrmStd = DrmStandard::DRM30;
    float nextDrmBw = 10.0f;
    if (drmDemod_.pollScanTune(nextDrmFreq, nextDrmStd, nextDrmBw)) {
        auto dc = drmDemod_.getConfig();
        dc.standard = nextDrmStd;
        dc.bandwidthKhz = nextDrmBw;
        drmDemod_.setConfig(dc);
        drmTargetFreqKhz_ = static_cast<double>(nextDrmFreq) / 1000.0;
        config_.frequencyHz = nextDrmFreq;
        centerFreqMHz_ = static_cast<double>(nextDrmFreq) / 1e6;
        if (sdrDevice_ && sdrDevice_->isRunning()) {
            sdrDevice_->setFrequency(nextDrmFreq);
        }
        drmDemod_.notifyScanTuned();
    }

    pumpAudio();

    renderTopBar();

    ImGui::Separator();
    ImGui::Spacing();

    if (ImGui::BeginTabBar("MainAppTabs", ImGuiTabBarFlags_None)) {
        if (ImGui::BeginTabItem("[TV] Analog TV Viewer")) {
            activeTab_ = static_cast<int>(ActiveTab::AnalogTv);
            renderAnalogTvTab();
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("[RF] VHF/UHF Spectrum & Waterfall")) {
            activeTab_ = static_cast<int>(ActiveTab::Spectrum);
            renderSpectrumTab();
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("[AM/FM] Sweep & Demod")) {
            activeTab_ = static_cast<int>(ActiveTab::AmFmSweep);
            renderAmFmSweepTab();
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("[DAB+] Digital Radio Tuner")) {
            activeTab_ = static_cast<int>(ActiveTab::DabPlus);
            renderDabPlusTab();
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("[DRM] DRM30 & DRM+ Tuner")) {
            activeTab_ = static_cast<int>(ActiveTab::Drm);
            renderDrmTab();
            ImGui::EndTabItem();
        }
        if (ImGui::BeginTabItem("[SYS] Diagnostics & Drivers")) {
            activeTab_ = static_cast<int>(ActiveTab::Diagnostics);
            renderDiagnosticsTab();
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    }
}

void MainWindow::renderTopBar() {
    SdrStats stats = sdrDevice_ ? sdrDevice_->getStats() : SdrStats{};

    const char* sources[] = { "rtl_tcp Network", "Local USB RTL-SDR (rtlsdr.dll)", "Synthetic Multi-Band RF Gen" };
    ImGui::SetNextItemWidth(250.0f);
    if (ImGui::Combo("SDR Source", &selectedSource_, sources, IM_ARRAYSIZE(sources))) {
        connectDevice();
    }

    ImGui::SameLine(0.0f, 12.0f);

    if (selectedSource_ == 0) {
        ImGui::SetNextItemWidth(125.0f);
        ImGui::InputText("Host", hostInput_, sizeof(hostInput_));
        ImGui::SameLine();
        ImGui::SetNextItemWidth(60.0f);
        ImGui::InputInt("Port", &portInput_, 0, 0);
        ImGui::SameLine();
    } else if (selectedSource_ == 1) {
        ImGui::SetNextItemWidth(55.0f);
        ImGui::InputInt("Dev#", &usbDeviceIdx_, 0, 0);
        usbDeviceIdx_ = std::max(0, usbDeviceIdx_);
        ImGui::SameLine();
    }

    if (stats.connected) {
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.7f, 0.15f, 0.15f, 1.0f));
        if (ImGui::Button("DISCONNECT")) {
            disconnectDevice();
        }
        ImGui::PopStyleColor();
    } else {
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.15f, 0.65f, 0.25f, 1.0f));
        if (ImGui::Button("CONNECT")) {
            connectDevice();
        }
        ImGui::PopStyleColor();
    }

    ImGui::SameLine(0.0f, 12.0f);

    if (stats.connected) {
        ImGui::TextColored(ImVec4(0.15f, 1.0f, 0.35f, 1.0f), "[ONLINE] %.1f KB/s", stats.currentKBytesPerSec);
    } else {
        ImGui::TextColored(ImVec4(1.0f, 0.3f, 0.3f, 1.0f), "[OFFLINE]");
    }

    if (directSamplingMode_ != 0) {
        ImGui::SameLine(0.0f, 10.0f);
        ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, 1.0f),
            directSamplingMode_ == 2 ? "[HF Q-ADC]" : "[HF I-ADC]");
    }
    if (std::abs(upconverterMHz_) > 0.01) {
        ImGui::SameLine(0.0f, 8.0f);
        ImGui::TextColored(ImVec4(0.3f, 0.9f, 1.0f, 1.0f), "[LO +%.1fM]", upconverterMHz_);
    }

    ImGui::Spacing();

    // Tuning Controls Row
    ImGui::PushItemWidth(135.0f);
    if (ImGui::InputDouble("Center (MHz)", &centerFreqMHz_, 0.05, 1.0, "%.4f")) {
        centerFreqMHz_ = std::max(0.1, std::min(1766.0, centerFreqMHz_));
        tuneToFrequency(static_cast<uint32_t>(std::round(centerFreqMHz_ * 1e6)));
    }
    ImGui::PopItemWidth();

    ImGui::SameLine();
    if (ImGui::Button("-1M"))   { centerFreqMHz_ = std::max(0.1, centerFreqMHz_ - 1.0);   tuneToFrequency(static_cast<uint32_t>(std::round(centerFreqMHz_ * 1e6))); }
    ImGui::SameLine();
    if (ImGui::Button("-100k")) { centerFreqMHz_ = std::max(0.1, centerFreqMHz_ - 0.1);   tuneToFrequency(static_cast<uint32_t>(std::round(centerFreqMHz_ * 1e6))); }
    ImGui::SameLine();
    if (ImGui::Button("+100k")) { centerFreqMHz_ = std::min(1766.0, centerFreqMHz_ + 0.1); tuneToFrequency(static_cast<uint32_t>(std::round(centerFreqMHz_ * 1e6))); }
    ImGui::SameLine();
    if (ImGui::Button("+1M"))   { centerFreqMHz_ = std::min(1766.0, centerFreqMHz_ + 1.0); tuneToFrequency(static_cast<uint32_t>(std::round(centerFreqMHz_ * 1e6))); }

    ImGui::SameLine(0.0f, 18.0f);

    const char* rates[] = { "1.024 MSPS", "2.048 MSPS (DAB+)", "2.400 MSPS (TV)", "2.560 MSPS", "2.880 MSPS", "3.200 MSPS" };
    ImGui::SetNextItemWidth(155.0f);
    if (ImGui::Combo("Rate", &sampleRateIdx_, rates, IM_ARRAYSIZE(rates))) {
        applySampleRateIndex(sampleRateIdx_);
    }

    ImGui::SameLine(0.0f, 12.0f);

    if (tunerAgc_) {
        ImGui::BeginDisabled();
        float dummyGain = 25.0f;
        ImGui::SetNextItemWidth(105.0f);
        ImGui::SliderFloat("Gain", &dummyGain, 0.0f, 49.6f, "Auto AGC");
        ImGui::EndDisabled();
    } else {
        float gainDb = static_cast<float>(gainTenthsDb_) / 10.0f;
        ImGui::SetNextItemWidth(105.0f);
        if (ImGui::SliderFloat("Gain", &gainDb, 0.0f, 49.6f, "%.1f dB")) {
            gainTenthsDb_ = static_cast<int>(std::round(gainDb * 10.0f));
            if (sdrDevice_) sdrDevice_->setGain(gainTenthsDb_);
        }
    }

    ImGui::SameLine();
    if (ImGui::Checkbox("AGC", &tunerAgc_)) {
        if (sdrDevice_) sdrDevice_->setTunerAgc(tunerAgc_);
    }

    ImGui::SameLine(0.0f, 10.0f);
    ImGui::SetNextItemWidth(65.0f);
    if (ImGui::InputInt("PPM", &freqCorrPpm_, 0, 0)) {
        freqCorrPpm_ = std::clamp(freqCorrPpm_, -200, 200);
        if (sdrDevice_) sdrDevice_->setFrequencyCorrection(freqCorrPpm_);
    }
}

void MainWindow::renderAnalogTvTab() {
    float availW = ImGui::GetContentRegionAvail().x;

    ImGui::Columns(2, "TvColumns", true);
    ImGui::SetColumnWidth(0, availW * 0.64f);

    // 1. LEFT COLUMN: TV Display
    ImGui::BeginChild("TvDisplayArea", ImVec2(0, 0), true);

    std::vector<uint32_t> rgbaPixels;
    int frameW = 0, frameH = 0;
    bool hasFrame = tvDemod_.getFrame(rgbaPixels, frameW, frameH);

    if (hasFrame && frameW > 0 && frameH > 0) {
        if (tvTextureId_ == 0) {
            glGenTextures(1, &tvTextureId_);
            glBindTexture(GL_TEXTURE_2D, tvTextureId_);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, frameW, frameH, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgbaPixels.data());
            tvTexWidth_ = frameW;
            tvTexHeight_ = frameH;
        } else if (tvTexWidth_ != frameW || tvTexHeight_ != frameH) {
            glBindTexture(GL_TEXTURE_2D, tvTextureId_);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, frameW, frameH, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgbaPixels.data());
            tvTexWidth_ = frameW;
            tvTexHeight_ = frameH;
        } else {
            glBindTexture(GL_TEXTURE_2D, tvTextureId_);
            glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, frameW, frameH, GL_RGBA, GL_UNSIGNED_BYTE, rgbaPixels.data());
        }
    }

    TvStats st = tvDemod_.getStats();
    TvConfig curCfg = tvDemod_.getConfig();

    ImGui::TextColored(st.hasSyncLock ? ImVec4(0.2f, 1.0f, 0.4f, 1.0f) : ImVec4(1.0f, 0.4f, 0.2f, 1.0f),
        "%s | %s (%.2f MHz) | %s",
        st.hasSyncLock ? "[SYNC LOCKED]" : "[NO SYNC LOCK]",
        curCfg.standard == TvStandard::NTSC_M ? "NTSC 525/60" : "PAL 625/50",
        centerFreqMHz_,
        curCfg.inverseVideo ? "Positive Video (SECAM L)" : "Negative Video (PAL/NTSC)");

    ImGui::SameLine(ImGui::GetContentRegionAvail().x - 110.0f);
    ImGui::TextColored(ImVec4(0.8f, 0.85f, 0.9f, 1.0f), "FPS: %.1f", st.frameRateFps);

    float screenAvailW = ImGui::GetContentRegionAvail().x - 10.0f;
    float screenAvailH = ImGui::GetContentRegionAvail().y - 26.0f;
    float displayW = screenAvailW;
    float displayH = displayW * (3.0f / 4.0f);
    if (displayH > screenAvailH) {
        displayH = screenAvailH;
        displayW = displayH * (4.0f / 3.0f);
    }

    ImVec2 screenP0 = ImGui::GetCursorScreenPos();
    ImVec2 screenP1(screenP0.x + displayW, screenP0.y + displayH);
    ImDrawList* drawList = ImGui::GetWindowDrawList();

    drawList->AddRectFilled(ImVec2(screenP0.x - 4, screenP0.y - 4), ImVec2(screenP1.x + 4, screenP1.y + 4), IM_COL32(20, 24, 30, 255), 6.0f);
    drawList->AddRect(ImVec2(screenP0.x - 4, screenP0.y - 4), ImVec2(screenP1.x + 4, screenP1.y + 4), IM_COL32(60, 75, 95, 255), 6.0f, 0, 2.0f);

    if (tvTextureId_ != 0) {
        ImGui::Image(static_cast<ImTextureID>(static_cast<uintptr_t>(tvTextureId_)), ImVec2(displayW, displayH));
    } else {
        drawList->AddRectFilled(screenP0, screenP1, IM_COL32(0, 0, 0, 255));
        drawList->AddText(ImVec2(screenP0.x + displayW * 0.35f, screenP0.y + displayH * 0.45f), IM_COL32(200, 210, 220, 255), "NO VIDEO SIGNAL");
        ImGui::Dummy(ImVec2(displayW, displayH));
    }

    ImGui::EndChild();

    ImGui::NextColumn();

    // 2. RIGHT COLUMN: Control Rack & Oscilloscope
    ImGui::BeginChild("TvControlRack", ImVec2(0, 0), true);

    ImGui::TextColored(ImVec4(0.2f, 0.8f, 1.0f, 1.0f), "ANALOG TV CONTROLS");
    ImGui::Separator();

    TvConfig cfg = tvDemod_.getConfig();

    const char* tvStandards[] = {
        "PAL B/G (625/50, +5.5M Audio)",
        "PAL I (625/50, +6.0M Audio)",
        "PAL D/K (625/50, +6.5M Audio)",
        "NTSC M (525/60, +4.5M Audio)",
        "SECAM L (Pos Video, +6.5M Audio)"
    };
    int stdIdx = static_cast<int>(cfg.standard);
    if (ImGui::Combo("Standard", &stdIdx, tvStandards, IM_ARRAYSIZE(tvStandards))) {
        cfg.standard = static_cast<TvStandard>(stdIdx);
        tvDemod_.setConfig(cfg);
    }

    ImGui::Spacing();

    auto* gen = dynamic_cast<TestSignalGenerator*>(sdrDevice_.get());
    if (selectedSource_ == 2 || gen != nullptr) {
        ImGui::TextColored(ImVec4(0.3f, 1.0f, 0.7f, 1.0f), "SYNTHETIC TRANSMITTER & TESTCARD");

        const char* patternNames[] = {
            "Philips PM5544 Testcard (Broadcast)",
            "EBU / SMPTE Colorbars",
            "Custom Image File (PNG / JPG / BMP)"
        };
        if (ImGui::Combo("Test Pattern", &selectedPatternType_, patternNames, IM_ARRAYSIZE(patternNames))) {
            if (gen) gen->setPatternType(static_cast<TestPatternType>(selectedPatternType_));
        }

        if (selectedPatternType_ == 2) {
            ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x - 100.0f);
            ImGui::InputTextWithHint("##ImagePath", "Path to .png / .jpg / .bmp...", customImagePath_, sizeof(customImagePath_));
            ImGui::SameLine();
            if (ImGui::Button("Load Image", ImVec2(90, 0))) {
                if (gen && customImagePath_[0] != '\0') {
                    if (gen->loadCustomImage(customImagePath_)) {
                        customImageStatus_ = gen->getLoadedImageInfo();
                    } else {
                        customImageStatus_ = "Error: File not found or unreadable";
                    }
                }
            }
            ImGui::TextDisabled("Status: %s", customImageStatus_.c_str());
        }

        if (ImGui::SliderFloat("RF Static Noise", &rfNoiseLevel_, 0.0f, 0.25f, "%.2f")) {
            if (gen) gen->setNoiseLevel(rfNoiseLevel_);
        }
        ImGui::Separator();
        ImGui::Spacing();
    }

    ImGui::TextColored(ImVec4(0.9f, 0.7f, 0.2f, 1.0f), "VHF DIRECT CHANNELS (CH 1 - 12)");

    struct VhfChannel { int ch; const char* name; uint32_t freqHz; };
    static const VhfChannel vhfChannels[12] = {
        { 1,  "CH 1 (45.00M)",   45000000 },
        { 2,  "CH 2 (48.25M)",   48250000 },
        { 3,  "CH 3 (55.25M)",   55250000 },
        { 4,  "CH 4 (62.25M)",   62250000 },
        { 5,  "CH 5 (175.25M)",  175250000 },
        { 6,  "CH 6 (182.25M)",  182250000 },
        { 7,  "CH 7 (189.25M)",  189250000 },
        { 8,  "CH 8 (196.25M)",  196250000 },
        { 9,  "CH 9 (203.25M)",  203250000 },
        { 10, "CH 10 (210.25M)", 210250000 },
        { 11, "CH 11 (217.25M)", 217250000 },
        { 12, "CH 12 (224.25M)", 224250000 },
    };

    float vhfBtnW = (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x * 3.0f) / 4.0f;
    if (vhfBtnW < 75.0f) vhfBtnW = 75.0f;

    for (int i = 0; i < 12; ++i) {
        bool isActive = (std::abs(centerFreqMHz_ - (vhfChannels[i].freqHz / 1e6)) < 0.05);
        if (isActive) {
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.15f, 0.65f, 0.3f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.2f, 0.75f, 0.35f, 1.0f));
        }
        if (ImGui::Button(vhfChannels[i].name, ImVec2(vhfBtnW, 0))) {
            tuneToFrequency(vhfChannels[i].freqHz);
        }
        if (isActive) ImGui::PopStyleColor(2);
        if ((i % 4) != 3) ImGui::SameLine();
    }

    ImGui::Spacing();
    ImGui::TextColored(ImVec4(0.9f, 0.7f, 0.2f, 1.0f), "UHF CHANNELS (BAND IV / V)");

    ImGui::SetNextItemWidth(70.0f);
    if (ImGui::InputInt("##UhfStartInput", &uhfStartChannel_, 1, 5)) {
        uhfStartChannel_ = std::clamp(uhfStartChannel_, 14, 64);
    }
    ImGui::SameLine();
    if (ImGui::Button("< -5")) uhfStartChannel_ = std::max(14, uhfStartChannel_ - 5);
    ImGui::SameLine();
    if (ImGui::Button("+5 >")) uhfStartChannel_ = std::min(64, uhfStartChannel_ + 5);
    ImGui::SameLine();
    ImGui::TextDisabled("CH %d - %d", uhfStartChannel_, uhfStartChannel_ + 5);

    float uhfBtnW = (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x * 2.0f) / 3.0f;
    if (uhfBtnW < 90.0f) uhfBtnW = 90.0f;

    for (int i = 0; i < 6; ++i) {
        int ch = uhfStartChannel_ + i;
        double freqMHz = 471.25 + (ch - 21) * 8.0;
        uint32_t freqHz = static_cast<uint32_t>(std::round(freqMHz * 1e6));

        char btnLabel[48];
        std::snprintf(btnLabel, sizeof(btnLabel), "CH %d (%.2fM)", ch, freqMHz);

        bool isActive = (std::abs(centerFreqMHz_ - freqMHz) < 0.05);
        if (isActive) {
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.15f, 0.65f, 0.3f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.2f, 0.75f, 0.35f, 1.0f));
        }
        if (ImGui::Button(btnLabel, ImVec2(uhfBtnW, 0))) {
            tuneToFrequency(freqHz);
        }
        if (isActive) ImGui::PopStyleColor(2);
        if ((i % 3) != 2 && i < 5) ImGui::SameLine();
    }

    ImGui::Spacing();
    ImGui::Separator();

    if (ImGui::SliderInt("Brightness", &cfg.brightness, -100, 100)) tvDemod_.setConfig(cfg);
    if (ImGui::SliderFloat("Contrast", &cfg.contrast, 0.2f, 3.0f, "%.2fx")) tvDemod_.setConfig(cfg);
    if (ImGui::Checkbox("Inverse Video Polarity", &cfg.inverseVideo)) tvDemod_.setConfig(cfg);

    ImGui::Spacing();
    ImGui::Separator();

    if (ImGui::Checkbox("Deinterlace", &cfg.deinterlace)) tvDemod_.setConfig(cfg);
    ImGui::SameLine();
    if (ImGui::Checkbox("Auto-Sync Lock", &cfg.autoSync)) tvDemod_.setConfig(cfg);
    if (!cfg.autoSync) {
        if (ImGui::SliderInt("Phase X", &cfg.manualX, -100, 100)) tvDemod_.setConfig(cfg);
        if (ImGui::SliderInt("Phase Y", &cfg.manualY, -100, 100)) tvDemod_.setConfig(cfg);
    }
    if (ImGui::SliderInt("Fine Line Clock", &cfg.fineFrequencyCorrection, -100, 100)) tvDemod_.setConfig(cfg);

    ImGui::Spacing();
    ImGui::Separator();

    ImGui::TextColored(ImVec4(0.3f, 1.0f, 0.5f, 1.0f), "VIDEO LINE SCOPE (IRE)");
    std::vector<float> waveform;
    float syncLevel = 90.0f, blackLevel = 80.0f;
    tvDemod_.getWaveform(waveform, syncLevel, blackLevel);

    if (ImPlot::BeginPlot("##ScanlinePlot", ImVec2(-1, 130), ImPlotFlags_NoLegend | ImPlotFlags_NoMouseText)) {
        ImPlot::SetupAxes("Sample", "Level");
        ImPlot::SetupAxesLimits(0, static_cast<double>(waveform.size()), 0, 160, ImPlotCond_Always);

        double syncY = syncLevel;
        double blackY = blackLevel;
        ImPlotSpec sSpec; sSpec.LineColor = ImVec4(1.0f, 0.2f, 0.2f, 0.7f);
        ImPlot::PlotInfLines("Sync Thresh", &syncY, 1, sSpec);

        ImPlotSpec bSpec; bSpec.LineColor = ImVec4(0.2f, 0.8f, 1.0f, 0.7f);
        ImPlot::PlotInfLines("Black Level", &blackY, 1, bSpec);

        if (!waveform.empty()) {
            std::vector<double> xs(waveform.size()), ys(waveform.size());
            for (size_t i = 0; i < waveform.size(); ++i) {
                xs[i] = static_cast<double>(i);
                ys[i] = static_cast<double>(waveform[i]);
            }
            ImPlotSpec wSpec;
            wSpec.LineColor = ImVec4(0.1f, 1.0f, 0.4f, 1.0f);
            wSpec.LineWeight = 1.8f;
            ImPlot::PlotLine("##Wave", xs.data(), ys.data(), static_cast<int>(waveform.size()), wSpec);
        }
        ImPlot::EndPlot();
    }

    ImGui::Spacing();
    ImGui::Separator();

    ImGui::TextColored(ImVec4(0.4f, 0.8f, 1.0f, 1.0f), "AUDIO SUBCARRIER");
    if (ImGui::Checkbox("Enable Sound Demod", &cfg.audioEnabled)) tvDemod_.setConfig(cfg);
    if (cfg.audioEnabled) {
        if (ImGui::SliderFloat("Volume##Tv", &cfg.audioVolume, 0.0f, 1.0f, "%.0f%%")) tvDemod_.setConfig(cfg);
    }

    ImGui::EndChild();
    ImGui::Columns(1);
}

void MainWindow::renderSpectrumTab() {
    float availW = ImGui::GetContentRegionAvail().x;
    float availH = ImGui::GetContentRegionAvail().y;

    SpectrumSnapshot snap;
    bool hasSnap = spectrumEngine_.getSnapshot(snap);

    float plotH = availH * 0.52f;
    if (ImPlot::BeginPlot("##RfPowerSpectrum", ImVec2(availW, plotH))) {
        ImPlot::SetupAxes("Frequency (MHz)", "Power (dBFS)");

        if (hasSnap && !snap.frequenciesMHz.empty()) {
            double startF = snap.frequenciesMHz.front();
            double endF = snap.frequenciesMHz.back();
            ImPlot::SetupAxesLimits(startF, endF, -110.0, 0.0, ImPlotCond_Always);

            std::vector<double> xs(snap.frequenciesMHz.begin(), snap.frequenciesMHz.end());
            std::vector<double> curY(snap.currentDbfs.begin(), snap.currentDbfs.end());
            std::vector<double> maxY(snap.maxHoldDbfs.begin(), snap.maxHoldDbfs.end());

            ImPlotSpec maxSpec;
            maxSpec.LineColor = ImVec4(0.2f, 0.8f, 0.9f, 0.6f);
            maxSpec.LineWeight = 1.0f;
            ImPlot::PlotLine("Max Hold", xs.data(), maxY.data(), static_cast<int>(xs.size()), maxSpec);

            ImPlotSpec fillSpec;
            fillSpec.FillColor = ImVec4(1.0f, 0.85f, 0.1f, 0.25f);
            ImPlot::PlotShaded("##Fill", xs.data(), curY.data(), static_cast<int>(xs.size()), -120.0, fillSpec);

            ImPlotSpec liveSpec;
            liveSpec.LineColor = ImVec4(1.0f, 0.85f, 0.1f, 1.0f);
            liveSpec.LineWeight = 1.8f;
            ImPlot::PlotLine("Live Trace", xs.data(), curY.data(), static_cast<int>(xs.size()), liveSpec);

            double curF = centerFreqMHz_;
            ImPlotSpec cSpec;
            cSpec.LineColor = ImVec4(0.95f, 0.15f, 0.15f, 0.9f);
            cSpec.LineWeight = 2.0f;
            ImPlot::PlotInfLines("Center Freq", &curF, 1, cSpec);

            char peakBuf[64];
            std::snprintf(peakBuf, sizeof(peakBuf), "Peak: %.4f MHz (%.1f dBFS)", snap.peakFreqMHz, snap.peakDbfs);
            ImPlotSpec pSpec;
            pSpec.LineColor = ImVec4(1.0f, 0.95f, 0.3f, 1.0f);
            ImPlot::PlotText(peakBuf, snap.peakFreqMHz, snap.peakDbfs + 6.0, ImVec2(0, 0), pSpec);
        }
        ImPlot::EndPlot();
    }

    ImGui::Spacing();

    float waterfallH = ImGui::GetContentRegionAvail().y - 38.0f;
    size_t wW = spectrumEngine_.getWaterfallWidth();
    size_t wH = spectrumEngine_.getWaterfallHeight();
    const auto& wPixels = spectrumEngine_.getWaterfallPixels();

    if (wW > 0 && wH > 0 && !wPixels.empty()) {
        if (waterfallTextureId_ == 0) {
            glGenTextures(1, &waterfallTextureId_);
            glBindTexture(GL_TEXTURE_2D, waterfallTextureId_);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, static_cast<int>(wW), static_cast<int>(wH), 0, GL_RGBA, GL_UNSIGNED_BYTE, wPixels.data());
            waterfallTexWidth_ = wW;
            waterfallTexHeight_ = wH;
        } else if (waterfallTexWidth_ != wW || waterfallTexHeight_ != wH) {
            glBindTexture(GL_TEXTURE_2D, waterfallTextureId_);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, static_cast<int>(wW), static_cast<int>(wH), 0, GL_RGBA, GL_UNSIGNED_BYTE, wPixels.data());
            waterfallTexWidth_ = wW;
            waterfallTexHeight_ = wH;
        } else if (spectrumEngine_.isWaterfallDirty()) {
            glBindTexture(GL_TEXTURE_2D, waterfallTextureId_);
            glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, static_cast<int>(wW), static_cast<int>(wH), GL_RGBA, GL_UNSIGNED_BYTE, wPixels.data());
            spectrumEngine_.clearWaterfallDirty();
        }
    }

    if (waterfallTextureId_ != 0 && waterfallH > 20.0f) {
        ImGui::Image(static_cast<ImTextureID>(static_cast<uintptr_t>(waterfallTextureId_)), ImVec2(availW, waterfallH));
    } else {
        ImGui::Dummy(ImVec2(availW, std::max(20.0f, waterfallH)));
    }

    if (ImGui::Button("Reset Max Hold")) spectrumEngine_.resetMaxHold();
    ImGui::SameLine(0.0f, 12.0f);

    const char* palettes[] = { "Turbo", "Viridis", "Plasma", "Fire" };
    static int curPalette = 0;
    ImGui::SetNextItemWidth(115.0f);
    if (ImGui::Combo("Palette", &curPalette, palettes, IM_ARRAYSIZE(palettes))) {
        spectrumEngine_.setWaterfallPalette(static_cast<WaterfallPalette>(curPalette));
    }

    ImGui::SameLine(0.0f, 15.0f);
    ImGui::TextColored(ImVec4(0.3f, 0.85f, 1.0f, 1.0f), "Presets:");
    ImGui::SameLine();
    if (ImGui::Button("DRM30 6.095M"))  tuneToFrequency(6095000);
    ImGui::SameLine();
    if (ImGui::Button("FM 98M"))        tuneToFrequency(98000000);
    ImGui::SameLine();
    if (ImGui::Button("Airband 128M"))  tuneToFrequency(128000000);
    ImGui::SameLine();
    if (ImGui::Button("DAB+ 5A"))       tuneToFrequency(174928000);
    ImGui::SameLine();
    if (ImGui::Button("DAB+ 11C"))      tuneToFrequency(220352000);
    ImGui::SameLine();
    if (ImGui::Button("ISM 433M"))      tuneToFrequency(433920000);
    ImGui::SameLine();
    if (ImGui::Button("UHF TV 550M"))   tuneToFrequency(550000000);
}

void MainWindow::renderAmFmSweepTab() {
    SweepSnapshot sweepSnap;
    bool hasSweep = sweepEngine_.getSnapshot(sweepSnap);
    bool sweeping = sweepEngine_.isActive();

    ImGui::TextColored(ImVec4(0.3f, 0.85f, 1.0f, 1.0f), "WIDEBAND SWEEP:");
    ImGui::SameLine();
    ImGui::SetNextItemWidth(85.0f);
    bool rangeEdited = ImGui::InputDouble("Start (MHz)", &sweepStartMHz_, 0.0, 0.0, "%.2f");
    ImGui::SameLine();
    ImGui::SetNextItemWidth(85.0f);
    rangeEdited |= ImGui::InputDouble("Stop (MHz)", &sweepStopMHz_, 0.0, 0.0, "%.2f");
    ImGui::SameLine();
    ImGui::SetNextItemWidth(65.0f);
    rangeEdited |= ImGui::InputInt("Dwell (ms)", &sweepDwellMs_, 0, 0);

    sweepStartMHz_ = std::max(0.15, std::min(1760.0, sweepStartMHz_));
    sweepStopMHz_ = std::max(sweepStartMHz_ + 0.10, std::min(1766.0, sweepStopMHz_));
    sweepDwellMs_ = std::max(15, std::min(500, sweepDwellMs_));

    if (rangeEdited) {
        SweepConfig sc = sweepEngine_.getConfig();
        sc.startFreqMHz = sweepStartMHz_;
        sc.stopFreqMHz = sweepStopMHz_;
        sc.dwellTimeMs = sweepDwellMs_;
        sweepEngine_.configure(sc);
    }

    ImGui::SameLine();
    if (!sweeping) {
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.10f, 0.55f, 0.25f, 1.0f));
        if (ImGui::Button("START SWEEP")) {
            SweepConfig sc = sweepEngine_.getConfig();
            sc.startFreqMHz = sweepStartMHz_;
            sc.stopFreqMHz = sweepStopMHz_;
            sc.dwellTimeMs = sweepDwellMs_;
            sweepEngine_.configure(sc);
            sweepEngine_.startSweep();
        }
        ImGui::PopStyleColor();
    } else {
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.75f, 0.18f, 0.18f, 1.0f));
        if (ImGui::Button("STOP SWEEP")) {
            sweepEngine_.stopSweep();
            tuneToFrequency(static_cast<uint32_t>(std::round(demodTargetFreqMHz_ * 1e6)));
        }
        ImGui::PopStyleColor();
    }

    ImGui::SameLine();
    if (ImGui::Button("Reset Max Hold##Sweep")) sweepEngine_.resetMaxHold();

    ImGui::SameLine();
    if (sweeping && hasSweep) {
        char progBuf[48];
        std::snprintf(progBuf, sizeof(progBuf), "%.2f MHz (#%u)", sweepSnap.currentScanFreqMHz, sweepSnap.sweepCount);
        ImGui::ProgressBar(sweepSnap.progress, ImVec2(140.0f, 0.0f), progBuf);
    } else {
        ImGui::TextColored(ImVec4(0.6f, 0.65f, 0.7f, 1.0f), "Idle (Demod Active)");
    }

    ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.3f, 1.0f), "Band Presets:");
    auto applyBandPreset = [&](double startM, double stopM, DemodMode mode, float bwHz, double defaultTuneM) {
        sweepStartMHz_ = startM;
        sweepStopMHz_ = stopM;
        SweepConfig sc = sweepEngine_.getConfig();
        sc.startFreqMHz = startM;
        sc.stopFreqMHz = stopM;
        sc.dwellTimeMs = sweepDwellMs_;
        sweepEngine_.configure(sc);

        AmFmConfig ac = amFmDemod_.getConfig();
        ac.mode = mode;
        ac.bandwidthHz = bwHz;
        ac.channelOffsetHz = 0.0;
        amFmDemod_.setConfig(ac);
        amFmDemod_.reset();

        demodTargetFreqMHz_ = defaultTuneM;
        if (!sweepEngine_.isActive()) {
            tuneToFrequency(static_cast<uint32_t>(std::round(defaultTuneM * 1e6)));
        }
    };

    ImGui::SameLine();
    if (ImGui::Button("FM Broadcast (88-108)")) applyBandPreset(88.0, 108.0, DemodMode::WFM, 180000.0f, 98.0);
    ImGui::SameLine();
    if (ImGui::Button("Airband AM (118-137)"))  applyBandPreset(118.0, 137.0, DemodMode::AM, 10000.0f, 128.0);
    ImGui::SameLine();
    if (ImGui::Button("2m Ham NFM (144-148)"))  applyBandPreset(144.0, 148.0, DemodMode::NFM, 12500.0f, 145.5);
    ImGui::SameLine();
    if (ImGui::Button("70cm / ISM (430-440)"))  applyBandPreset(430.0, 440.0, DemodMode::NFM, 12500.0f, 433.92);

    ImGui::TextColored(ImVec4(0.3f, 0.95f, 0.65f, 1.0f), "MW / SW Analog AM:");
    ImGui::SameLine();
    if (ImGui::Button("LW (0.15-0.30)"))   applyBandPreset(0.15,  0.30, DemodMode::AM, 9000.0f,  0.198);
    ImGui::SameLine();
    if (ImGui::Button("MW (0.53-1.71)"))   applyBandPreset(0.53,  1.71, DemodMode::AM, 9000.0f,  0.999);
    ImGui::SameLine();
    if (ImGui::Button("49m (5.85-6.25)"))  applyBandPreset(5.85,  6.25, DemodMode::AM, 9000.0f,  6.000);
    ImGui::SameLine();
    if (ImGui::Button("41m (7.15-7.50)"))  applyBandPreset(7.15,  7.50, DemodMode::AM, 9000.0f,  7.200);
    ImGui::SameLine();
    if (ImGui::Button("31m (9.40-9.95)"))  applyBandPreset(9.40,  9.95, DemodMode::AM, 9000.0f,  9.550);
    ImGui::SameLine();
    if (ImGui::Button("25m (11.6-12.15)")) applyBandPreset(11.60, 12.15, DemodMode::AM, 9000.0f, 11.800);
    ImGui::SameLine();
    if (ImGui::Button("19m (15.1-15.85)")) applyBandPreset(15.10, 15.85, DemodMode::AM, 9000.0f, 15.400);
    ImGui::SameLine();
    if (ImGui::Button("16m (17.48-17.95)"))applyBandPreset(17.48, 17.95, DemodMode::AM, 9000.0f, 17.650);
    ImGui::SameLine();
    if (ImGui::Button("SW Low (3-14.4)"))  applyBandPreset(3.00, 14.40, DemodMode::AM, 9000.0f,  9.550);
    ImGui::SameLine();
    if (ImGui::Button("SW Full (3-26.1)")) applyBandPreset(3.00, 26.10, DemodMode::AM, 9000.0f, 11.800);

    ImGui::Separator();
    ImGui::Spacing();

    float availH = ImGui::GetContentRegionAvail().y;
    ImGui::BeginChild("AmFmDemodPanel", ImVec2(315.0f, availH), true);

    ImGui::TextColored(ImVec4(0.3f, 0.85f, 1.0f, 1.0f), "AM / FM DEMODULATOR");
    ImGui::Separator();
    ImGui::Spacing();

    AmFmConfig ac = amFmDemod_.getConfig();
    AmFmStats as = amFmDemod_.getStats();

    const char* modes[] = { "AM (Envelope)", "NFM (Narrowband FM)", "WFM (Wideband FM)" };
    int curMode = static_cast<int>(ac.mode);
    if (ImGui::Combo("Mode", &curMode, modes, IM_ARRAYSIZE(modes))) {
        ac.mode = static_cast<DemodMode>(curMode);
        if (ac.mode == DemodMode::AM)       ac.bandwidthHz = 10000.0f;
        else if (ac.mode == DemodMode::NFM) ac.bandwidthHz = 12500.0f;
        else                                ac.bandwidthHz = 180000.0f;
        amFmDemod_.setConfig(ac);
        amFmDemod_.reset();
    }

    ImGui::SetNextItemWidth(160.0f);
    ImGui::InputDouble("Freq (MHz)##Demod", &demodTargetFreqMHz_, 0.005, 0.05, "%.4f");
    ImGui::SameLine();
    if (ImGui::Button("Tune")) {
        sweepEngine_.stopSweep();
        tuneToFrequency(static_cast<uint32_t>(std::round(demodTargetFreqMHz_ * 1e6)));
    }

    // MW / SW kHz Stepper & HF Front-End controls when tuned below 30 MHz
    if (demodTargetFreqMHz_ < 30.0 || sweepStartMHz_ < 30.0) {
        ImGui::TextColored(ImVec4(0.3f, 0.95f, 0.65f, 1.0f), "HF/MW: %.1f kHz", demodTargetFreqMHz_ * 1000.0);
        auto stepKhz = [&](double dk) {
            sweepEngine_.stopSweep();
            demodTargetFreqMHz_ = std::clamp(demodTargetFreqMHz_ + dk / 1000.0, 0.10, 1766.0);
            tuneToFrequency(static_cast<uint32_t>(std::round(demodTargetFreqMHz_ * 1e6)));
        };
        if (ImGui::SmallButton("-9k")) stepKhz(-9.0);
        ImGui::SameLine();
        if (ImGui::SmallButton("-5k")) stepKhz(-5.0);
        ImGui::SameLine();
        if (ImGui::SmallButton("-1k")) stepKhz(-1.0);
        ImGui::SameLine();
        if (ImGui::SmallButton("+1k")) stepKhz(+1.0);
        ImGui::SameLine();
        if (ImGui::SmallButton("+5k")) stepKhz(+5.0);
        ImGui::SameLine();
        if (ImGui::SmallButton("+9k")) stepKhz(+9.0);

        const char* dsItemsAm[] = { "Off (VHF/UHF / V4)", "I-ADC Direct", "Q-ADC Direct (V3 HF)" };
        if (ImGui::Combo("HF Mode##Am", &directSamplingMode_, dsItemsAm, IM_ARRAYSIZE(dsItemsAm))) {
            config_.directSampling = directSamplingMode_;
            if (sdrDevice_ && sdrDevice_->isRunning()) {
                sdrDevice_->setDirectSampling(directSamplingMode_);
            }
        }
    }

    if (hasSweep && ImGui::Button("Tune to Sweep Peak", ImVec2(-1.0f, 0.0f))) {
        sweepEngine_.stopSweep();
        demodTargetFreqMHz_ = static_cast<double>(sweepSnap.peakFreqMHz);
        tuneToFrequency(static_cast<uint32_t>(std::round(demodTargetFreqMHz_ * 1e6)));
    }

    float bwKhz = ac.bandwidthHz / 1000.0f;
    if (ImGui::SliderFloat("IF BW (kHz)", &bwKhz, 2.0f, 240.0f, "%.1f kHz")) {
        ac.bandwidthHz = bwKhz * 1000.0f;
        amFmDemod_.setConfig(ac);
    }

    if (ImGui::SliderFloat("Squelch (dBFS)", &ac.squelchDbfs, -105.0f, 0.0f, "%.1f dB")) {
        amFmDemod_.setConfig(ac);
    }

    if (ac.mode != DemodMode::AM) {
        const char* deemphItems[] = { "Off", "50 us (EU / Intl)", "75 us (US)" };
        int dIdx = (ac.deemphasisUs < 1.0f) ? 0 : (ac.deemphasisUs < 62.0f ? 1 : 2);
        if (ImGui::Combo("De-emphasis", &dIdx, deemphItems, IM_ARRAYSIZE(deemphItems))) {
            ac.deemphasisUs = (dIdx == 0) ? 0.0f : (dIdx == 1 ? 50.0f : 75.0f);
            amFmDemod_.setConfig(ac);
        }
    }

    ImGui::Spacing();
    if (ImGui::Checkbox("Enable Audio Output", &ac.audioEnabled)) amFmDemod_.setConfig(ac);
    if (ac.audioEnabled) {
        float volPct = ac.volume * 100.0f;
        if (ImGui::SliderFloat("Volume##AmFm", &volPct, 0.0f, 100.0f, "%.0f%%")) {
            ac.volume = std::clamp(volPct / 100.0f, 0.0f, 1.0f);
            amFmDemod_.setConfig(ac);
        }
        if (sweeping) ImGui::TextColored(ImVec4(1.0f, 0.7f, 0.2f, 1.0f), "Audio paused during sweep");
    }

    ImGui::Spacing();
    ImGui::Separator();
    ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.3f, 1.0f), "SIGNAL & SQUELCH");

    float rssiNorm = std::max(0.0f, std::min(1.0f, (as.signalRssiDbfs + 100.0f) / 100.0f));
    char rssiBuf[48];
    std::snprintf(rssiBuf, sizeof(rssiBuf), "%.1f dBFS", as.signalRssiDbfs);
    ImGui::ProgressBar(rssiNorm, ImVec2(-1.0f, 0.0f), rssiBuf);

    if (as.squelchOpen) {
        ImGui::TextColored(ImVec4(0.2f, 1.0f, 0.4f, 1.0f), "[OPEN] SQUELCH OPEN (RX)");
    } else {
        ImGui::TextColored(ImVec4(0.7f, 0.4f, 0.4f, 1.0f), "[MUTE] SQUELCH MUTED");
    }

    ImGui::Spacing();
    ImGui::TextColored(ImVec4(0.3f, 0.85f, 1.0f, 1.0f), "AF AUDIO SCOPE");
    std::vector<float> afWave;
    amFmDemod_.getWaveform(afWave);
    float scopeH = ImGui::GetContentRegionAvail().y;
    if (scopeH > 80.0f && ImPlot::BeginPlot("##AfAudioScope", ImVec2(-1.0f, scopeH), ImPlotFlags_NoLegend)) {
        ImPlot::SetupAxes(nullptr, nullptr, ImPlotAxisFlags_NoTickLabels, ImPlotAxisFlags_NoTickLabels);
        ImPlot::SetupAxesLimits(0.0, static_cast<double>(afWave.size()), -1.05, 1.05, ImPlotCond_Always);
        if (!afWave.empty()) {
            ImPlotSpec afSpec;
            afSpec.LineColor = ImVec4(0.2f, 1.0f, 0.55f, 1.0f);
            afSpec.LineWeight = 1.5f;
            ImPlot::PlotLine("AF", afWave.data(), static_cast<int>(afWave.size()), 1.0, 0.0, afSpec);
        }
        ImPlot::EndPlot();
    }

    ImGui::EndChild();
    ImGui::SameLine();

    ImGui::BeginChild("AmFmSweepPlots", ImVec2(0.0f, availH), false);
    float rightW = ImGui::GetContentRegionAvail().x;
    float rightH = ImGui::GetContentRegionAvail().y;

    float plotH = rightH * 0.52f;
    if (ImPlot::BeginPlot("##WidebandSweepSpectrum", ImVec2(rightW, plotH))) {
        ImPlot::SetupAxes("Frequency (MHz)", "Power (dBFS)");

        if (hasSweep && !sweepSnap.frequenciesMHz.empty()) {
            double startF = sweepSnap.frequenciesMHz.front();
            double endF = sweepSnap.frequenciesMHz.back();
            ImPlot::SetupAxesLimits(startF, endF, -110.0, 0.0, ImPlotCond_Always);

            std::vector<double> xs(sweepSnap.frequenciesMHz.begin(), sweepSnap.frequenciesMHz.end());
            std::vector<double> curY(sweepSnap.currentDbfs.begin(), sweepSnap.currentDbfs.end());
            std::vector<double> maxY(sweepSnap.maxHoldDbfs.begin(), sweepSnap.maxHoldDbfs.end());

            ImPlotSpec maxSpec; maxSpec.LineColor = ImVec4(0.2f, 0.8f, 0.9f, 0.6f); maxSpec.LineWeight = 1.0f;
            ImPlot::PlotLine("Max Hold", xs.data(), maxY.data(), static_cast<int>(xs.size()), maxSpec);

            ImPlotSpec fillSpec; fillSpec.FillColor = ImVec4(1.0f, 0.85f, 0.1f, 0.25f);
            ImPlot::PlotShaded("##SweepFill", xs.data(), curY.data(), static_cast<int>(xs.size()), -120.0, fillSpec);

            ImPlotSpec liveSpec; liveSpec.LineColor = ImVec4(1.0f, 0.85f, 0.1f, 1.0f); liveSpec.LineWeight = 1.6f;
            ImPlot::PlotLine("Sweep Trace", xs.data(), curY.data(), static_cast<int>(xs.size()), liveSpec);

            double tunedF = demodTargetFreqMHz_;
            ImPlotSpec cSpec; cSpec.LineColor = ImVec4(0.95f, 0.2f, 0.2f, 0.95f); cSpec.LineWeight = 2.0f;
            ImPlot::PlotInfLines("Tuned", &tunedF, 1, cSpec);

            char peakBuf[64];
            std::snprintf(peakBuf, sizeof(peakBuf), "Peak: %.3f MHz (%.1f dBFS)", sweepSnap.peakFreqMHz, sweepSnap.peakDbfs);
            ImPlotSpec pSpec; pSpec.LineColor = ImVec4(1.0f, 0.95f, 0.3f, 1.0f);
            ImPlot::PlotText(peakBuf, sweepSnap.peakFreqMHz, sweepSnap.peakDbfs + 6.0, ImVec2(0, 0), pSpec);

            if (ImPlot::IsPlotHovered() && ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
                ImPlotPoint pt = ImPlot::GetPlotMousePos();
                if (pt.x >= startF && pt.x <= endF) {
                    sweepEngine_.stopSweep();
                    demodTargetFreqMHz_ = pt.x;
                    tuneToFrequency(static_cast<uint32_t>(std::round(pt.x * 1e6)));
                }
            }
        }
        ImPlot::EndPlot();
    }

    ImGui::Spacing();

    float wfH = ImGui::GetContentRegionAvail().y - 34.0f;
    size_t swW = sweepEngine_.getWaterfallWidth();
    size_t swH = sweepEngine_.getWaterfallHeight();
    const auto& swPixels = sweepEngine_.getWaterfallPixels();

    if (swW > 0 && swH > 0 && !swPixels.empty()) {
        if (sweepWaterfallTextureId_ == 0) {
            glGenTextures(1, &sweepWaterfallTextureId_);
            glBindTexture(GL_TEXTURE_2D, sweepWaterfallTextureId_);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, static_cast<int>(swW), static_cast<int>(swH), 0, GL_RGBA, GL_UNSIGNED_BYTE, swPixels.data());
            sweepWaterfallTexWidth_ = swW;
            sweepWaterfallTexHeight_ = swH;
        } else if (sweepWaterfallTexWidth_ != swW || sweepWaterfallTexHeight_ != swH) {
            glBindTexture(GL_TEXTURE_2D, sweepWaterfallTextureId_);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, static_cast<int>(swW), static_cast<int>(swH), 0, GL_RGBA, GL_UNSIGNED_BYTE, swPixels.data());
            sweepWaterfallTexWidth_ = swW;
            sweepWaterfallTexHeight_ = swH;
        } else if (sweepEngine_.isWaterfallDirty()) {
            glBindTexture(GL_TEXTURE_2D, sweepWaterfallTextureId_);
            glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, static_cast<int>(swW), static_cast<int>(swH), GL_RGBA, GL_UNSIGNED_BYTE, swPixels.data());
            sweepEngine_.clearWaterfallDirty();
        }
    }

    if (sweepWaterfallTextureId_ != 0 && wfH > 20.0f) {
        ImGui::Image(static_cast<ImTextureID>(static_cast<uintptr_t>(sweepWaterfallTextureId_)), ImVec2(rightW, wfH));
    } else {
        ImGui::Dummy(ImVec2(rightW, std::max(20.0f, wfH)));
    }

    const char* palettes[] = { "Turbo", "Viridis", "Plasma", "Fire" };
    ImGui::SetNextItemWidth(140.0f);
    if (ImGui::Combo("Waterfall Palette##Sweep", &sweepPaletteIdx_, palettes, IM_ARRAYSIZE(palettes))) {
        sweepEngine_.setWaterfallPalette(static_cast<WaterfallPalette>(sweepPaletteIdx_));
    }
    ImGui::SameLine(0.0f, 15.0f);
    ImGui::TextDisabled("Tip: Click any signal on the sweep plot to stop sweeping & demodulate it.");

    ImGui::EndChild();
}

void MainWindow::renderDabPlusTab() {
    DabSnapshot snap;
    dabDemod_.getSnapshot(snap);
    DabConfig dCfg = dabDemod_.getConfig();
    bool scanning = dabDemod_.isScanning();

    const DabBand curBand = (dabBandIdx_ == 0) ? DabBand::BandIII : DabBand::LBand;
    const auto& channels = DabDemod::getChannels(curBand);
    if (dabChannelIdx_ < 0 || dabChannelIdx_ >= static_cast<int>(channels.size())) {
        dabChannelIdx_ = 0;
    }

    // Top DAB+ Control Bar
    ImGui::TextColored(ImVec4(0.2f, 0.9f, 1.0f, 1.0f), "DAB+ (ETSI EN 300 401 MODE I):");
    ImGui::SameLine();

    const char* bands[] = { "VHF Band III (5A - 13F)", "L-Band (LA - LW)" };
    ImGui::SetNextItemWidth(195.0f);
    if (ImGui::Combo("##DabBand", &dabBandIdx_, bands, IM_ARRAYSIZE(bands))) {
        dabChannelIdx_ = 0;
        dCfg.band = (dabBandIdx_ == 0) ? DabBand::BandIII : DabBand::LBand;
        dCfg.channelIndex = 0;
        dabDemod_.setConfig(dCfg);
    }

    ImGui::SameLine();
    if (config_.sampleRateHz != 2048000) {
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.75f, 0.45f, 0.08f, 1.0f));
        if (ImGui::Button("Set 2.048 MSPS (DAB Optimal)")) {
            applySampleRateIndex(1); // 2.048 MSPS
        }
        ImGui::PopStyleColor();
    } else {
        ImGui::TextColored(ImVec4(0.2f, 1.0f, 0.45f, 1.0f), "[2.048 MSPS Optimal]");
    }

    ImGui::SameLine(0.0f, 12.0f);
    if (!scanning) {
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.10f, 0.55f, 0.25f, 1.0f));
        if (ImGui::Button("AUTO-SCAN BAND")) {
            sweepEngine_.stopSweep();
            if (config_.sampleRateHz != 2048000) applySampleRateIndex(1);
            dabDemod_.startBandScan(curBand);
        }
        ImGui::PopStyleColor();
    } else {
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.75f, 0.18f, 0.18f, 1.0f));
        if (ImGui::Button("STOP SCAN")) {
            dabDemod_.stopBandScan();
        }
        ImGui::PopStyleColor();
        ImGui::SameLine();
        ImGui::ProgressBar(dabDemod_.getScanProgress(), ImVec2(140.0f, 0.0f));
    }

    ImGui::SameLine(0.0f, 15.0f);
    ImGui::TextColored(ImVec4(0.95f, 0.8f, 0.25f, 1.0f), "Quick Test Mux:");
    ImGui::SameLine();
    if (ImGui::Button("5A (174.928M)"))  { dabBandIdx_ = 0; dabChannelIdx_ = 0;  tuneToFrequency(174928000); }
    ImGui::SameLine();
    if (ImGui::Button("11C (220.352M)")) { dabBandIdx_ = 0; dabChannelIdx_ = 28; tuneToFrequency(220352000); }
    ImGui::SameLine();
    if (ImGui::Button("12B (225.648M)")) { dabBandIdx_ = 0; dabChannelIdx_ = 32; tuneToFrequency(225648000); }

    ImGui::Separator();
    ImGui::Spacing();

    float availH = ImGui::GetContentRegionAvail().y;

    // LEFT PANEL: Channel Grid, Lock Telemetry, Services & Scan Results
    ImGui::BeginChild("DabLeftPanel", ImVec2(380.0f, availH), true);

    ImGui::TextColored(ImVec4(0.3f, 0.9f, 1.0f, 1.0f), "ENSEMBLE TUNER & SYNC STATUS");
    ImGui::Separator();

    // Sync LEDs
    ImGui::TextColored(snap.stats.nullSyncLocked ? ImVec4(0.2f, 1.0f, 0.4f, 1.0f) : ImVec4(0.55f, 0.55f, 0.6f, 1.0f),
        snap.stats.nullSyncLocked ? "[NULL: LOCK]" : "[NULL: ----]");
    ImGui::SameLine();
    ImGui::TextColored(snap.stats.prsLocked ? ImVec4(0.2f, 1.0f, 0.4f, 1.0f) : ImVec4(0.55f, 0.55f, 0.6f, 1.0f),
        snap.stats.prsLocked ? "[PRS: LOCK]" : "[PRS: ----]");
    ImGui::SameLine();
    ImGui::TextColored(snap.stats.ofdmLocked ? ImVec4(0.2f, 1.0f, 0.4f, 1.0f) : ImVec4(1.0f, 0.4f, 0.25f, 1.0f),
        snap.stats.ofdmLocked ? "[OFDM: LOCK]" : "[OFDM: UNLOCK]");

    ImGui::Text("Channel:  %s (%.3f MHz)", snap.stats.channelName.c_str(), snap.stats.tunedFreqHz / 1e6);
    ImGui::Text("Ensemble: %s (EId: 0x%04X)", snap.stats.ensembleLabel.c_str(), snap.stats.ensembleId);
    ImGui::Text("RSSI: %.1f dBFS | Shoulder: %.1f dB | Null Dip: %.1f dB",
        snap.stats.rssiDbfs, snap.stats.shoulderDb, snap.stats.nullDepthDb);
    ImGui::Text("MER/SNR: %.1f dB | CFO: %+.1f Hz | Frames: %u",
        snap.stats.snrDb, snap.stats.cfoHz, snap.stats.framesSynced);

    float snrNorm = std::max(0.0f, std::min(1.0f, snap.stats.snrDb / 28.0f));
    char snrBuf[48];
    std::snprintf(snrBuf, sizeof(snrBuf), "OFDM SNR: %.1f dB", snap.stats.snrDb);
    ImGui::ProgressBar(snrNorm, ImVec2(-1.0f, 0.0f), snrBuf);

    // Fine tuning & AFC
    if (ImGui::Checkbox("Auto AFC", &dCfg.autoAfc)) dabDemod_.setConfig(dCfg);
    ImGui::SameLine();
    if (ImGui::Checkbox("Audio Monitor", &dCfg.audioEnabled)) dabDemod_.setConfig(dCfg);
    if (ImGui::SliderFloat("Fine Trim (kHz)", &dCfg.fineOffsetHz, -50000.0f, 50000.0f, "%.0f Hz")) {
        dabDemod_.setConfig(dCfg);
    }
    if (dCfg.audioEnabled) {
        if (ImGui::SliderFloat("Volume##Dab", &dCfg.volume, 0.0f, 1.0f, "%.0f%%")) dabDemod_.setConfig(dCfg);
    }

    ImGui::Spacing();
    ImGui::Separator();

    // Channel Block Grid (scrollable)
    ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.3f, 1.0f),
        dabBandIdx_ == 0 ? "VHF BAND III BLOCKS (5A - 13F)" : "L-BAND BLOCKS (LA - LW)");

    ImGui::BeginChild("DabChanGrid", ImVec2(0, 165.0f), true);
    int cols = 6;
    float btnW = (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x * (cols - 1)) / static_cast<float>(cols);
    for (size_t i = 0; i < channels.size(); ++i) {
        bool active = (std::abs(centerFreqMHz_ - (channels[i].freqHz / 1e6)) < 0.08);
        if (active) {
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.15f, 0.65f, 0.3f, 1.0f));
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.2f, 0.75f, 0.35f, 1.0f));
        }
        if (ImGui::Button(channels[i].name, ImVec2(btnW, 0))) {
            dabDemod_.stopBandScan();
            dabChannelIdx_ = static_cast<int>(i);
            dCfg.channelIndex = dabChannelIdx_;
            dCfg.band = curBand;
            dabDemod_.setConfig(dCfg);
            tuneToFrequency(channels[i].freqHz);
        }
        if (active) ImGui::PopStyleColor(2);
        if (ImGui::IsItemHovered()) {
            ImGui::SetTooltip("Block %s: %.3f MHz", channels[i].name, channels[i].freqHz / 1e6);
        }
        if ((static_cast<int>(i) % cols) != (cols - 1) && i + 1 < channels.size()) {
            ImGui::SameLine();
        }
    }
    ImGui::EndChild();

    ImGui::Spacing();
    ImGui::TextColored(ImVec4(0.3f, 1.0f, 0.6f, 1.0f), "MULTIPLEX SERVICES (%zu)", snap.stats.services.size());
    ImGui::BeginChild("DabServices", ImVec2(0, 125.0f), true);
    if (snap.stats.services.empty()) {
        ImGui::TextDisabled("Tune to a DAB+ ensemble (or click 5A / 11C / 12B in Synthetic mode).");
    } else {
        for (size_t i = 0; i < snap.stats.services.size(); ++i) {
            const auto& svc = snap.stats.services[i];
            bool sel = (dCfg.selectedServiceIdx == static_cast<int>(i));
            char row[160];
            std::snprintf(row, sizeof(row), "%s  |  %d kbps %s (%s)",
                svc.label.c_str(), svc.bitrateKbps, svc.codec.c_str(), svc.protection.c_str());
            if (ImGui::Selectable(row, sel)) {
                dCfg.selectedServiceIdx = static_cast<int>(i);
                dabDemod_.setConfig(dCfg);
            }
        }
    }
    ImGui::EndChild();

    // Scan results table
    auto scanRes = dabDemod_.getScanResults();
    if (!scanRes.empty()) {
        ImGui::Spacing();
        ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.3f, 1.0f), "DETECTED ENSEMBLES (CLICK TO TUNE)");
        ImGui::BeginChild("DabScanList", ImVec2(0, 0), true);
        int detectedCount = 0;
        for (const auto& e : scanRes) {
            if (!e.signalDetected) continue;
            detectedCount++;
            char line[160];
            std::snprintf(line, sizeof(line), "%-4s %.3f MHz | SNR %.1f dB | %s",
                e.channelName.c_str(), e.freqHz / 1e6, e.snrDb, e.ensembleLabel.c_str());
            if (ImGui::Selectable(line)) {
                dabChannelIdx_ = e.channelIndex;
                tuneToFrequency(e.freqHz);
            }
        }
        if (detectedCount == 0) {
            ImGui::TextDisabled("No active ensembles detected yet (%zu blocks scanned).", scanRes.size());
        }
        ImGui::EndChild();
    }

    ImGui::EndChild();
    ImGui::SameLine();

    // RIGHT PANEL: DAB+ 1.536 MHz OFDM Spectrum + DQPSK Constellation + CIR / Null Envelope
    ImGui::BeginChild("DabRightPlots", ImVec2(0, availH), false);
    float rw = ImGui::GetContentRegionAvail().x;
    float rh = ImGui::GetContentRegionAvail().y;

    // 1. DAB Channel Spectrum with +/- 768 kHz ETSI Mask
    float topH = rh * 0.46f;
    if (ImPlot::BeginPlot("DAB+ 1.536 MHz Channel Spectrum (Mode I, 1536 Carriers)", ImVec2(rw, topH))) {
        ImPlot::SetupAxes("Offset from Block Center (kHz)", "Power (dBFS)");
        ImPlot::SetupAxesLimits(-1024.0, 1024.0, -105.0, 0.0, ImPlotCond_Always);

        if (!snap.specFreqKhz.empty()) {
            ImPlotSpec fillSpec; fillSpec.FillColor = ImVec4(0.0f, 0.85f, 1.0f, 0.22f);
            ImPlot::PlotShaded("##DabFill", snap.specFreqKhz.data(), snap.specPowerDbfs.data(),
                static_cast<int>(snap.specFreqKhz.size()), -115.0, fillSpec);

            ImPlotSpec lineSpec; lineSpec.LineColor = ImVec4(0.1f, 0.9f, 1.0f, 1.0f); lineSpec.LineWeight = 1.6f;
            ImPlot::PlotLine("DAB+ OFDM", snap.specFreqKhz.data(), snap.specPowerDbfs.data(),
                static_cast<int>(snap.specFreqKhz.size()), lineSpec);

            // ETSI 1.536 MHz channel edges (+/-768 kHz)
            double maskEdges[2] = { -768.0, 768.0 };
            ImPlotSpec mSpec; mSpec.LineColor = ImVec4(1.0f, 0.4f, 0.2f, 0.85f); mSpec.LineWeight = 1.5f;
            ImPlot::PlotInfLines("1.536 MHz Mask", maskEdges, 2, mSpec);
        }
        ImPlot::EndPlot();
    }

    ImGui::Spacing();
    float botH = ImGui::GetContentRegionAvail().y;

    // 2. Bottom Left: Live DQPSK Constellation
    float constW = rw * 0.44f;
    if (ImPlot::BeginPlot("DQPSK Constellation (1536 Carriers)", ImVec2(constW, botH), ImPlotFlags_Equal | ImPlotFlags_NoLegend)) {
        ImPlot::SetupAxes("I", "Q");
        ImPlot::SetupAxesLimits(-1.6, 1.6, -1.6, 1.6, ImPlotCond_Always);
        if (!snap.constI.empty()) {
            ImPlotSpec scSpec;
            scSpec.Marker = ImPlotMarker_Circle;
            scSpec.MarkerSize = 2.6f;
            scSpec.MarkerFillColor = ImVec4(0.2f, 1.0f, 0.55f, 0.85f);
            scSpec.MarkerLineColor = ImVec4(0.2f, 1.0f, 0.55f, 0.85f);
            ImPlot::PlotScatter("DQPSK", snap.constI.data(), snap.constQ.data(), static_cast<int>(snap.constI.size()), scSpec);
        }
        ImPlot::EndPlot();
    }

    ImGui::SameLine();

    // 3. Bottom Right: Stacked CIR + Null-Symbol Frame Envelope
    ImGui::BeginChild("DabRightSubPlots", ImVec2(0, botH), false);
    float subH = (botH - 8.0f) * 0.5f;

    if (ImPlot::BeginPlot("Channel Impulse Response (PRS CIR)", ImVec2(-1.0f, subH), ImPlotFlags_NoLegend)) {
        ImPlot::SetupAxes("Delay (us)", "Rel (dB)");
        ImPlot::SetupAxesLimits(0.0, 62.0, -45.0, 2.0, ImPlotCond_Always);
        if (!snap.cirDelayUs.empty()) {
            ImPlotSpec cirSpec; cirSpec.LineColor = ImVec4(1.0f, 0.78f, 0.2f, 1.0f); cirSpec.LineWeight = 1.6f;
            ImPlot::PlotLine("CIR", snap.cirDelayUs.data(), snap.cirMagDb.data(), static_cast<int>(snap.cirDelayUs.size()), cirSpec);
        }
        ImPlot::EndPlot();
    }

    if (ImPlot::BeginPlot("Frame Envelope (96 ms Null Symbol Dip)", ImVec2(-1.0f, subH), ImPlotFlags_NoLegend)) {
        ImPlot::SetupAxes("Time Slot", "Amp");
        ImPlot::SetupAxesLimits(0.0, static_cast<double>(snap.envTrace.size()), 0.0, 0.65, ImPlotCond_Always);
        if (!snap.envTrace.empty()) {
            ImPlotSpec envSpec; envSpec.LineColor = ImVec4(0.4f, 0.85f, 1.0f, 1.0f); envSpec.LineWeight = 1.5f;
            ImPlot::PlotLine("Env", snap.envTrace.data(), static_cast<int>(snap.envTrace.size()), 1.0, 0.0, envSpec);
        }
        ImPlot::EndPlot();
    }

    ImGui::EndChild();
    ImGui::EndChild();
}

void MainWindow::renderDrmTab() {
    DrmSnapshot snap;
    drmDemod_.getSnapshot(snap);
    DrmConfig dCfg = drmDemod_.getConfig();
    bool scanning = drmDemod_.isScanning();

    // Top DRM Mode & HF Front-End Strip
    ImGui::TextColored(ImVec4(0.3f, 0.9f, 1.0f, 1.0f), "DRM (ETSI ES 201 980):");
    ImGui::SameLine();

    const char* stdItems[] = { "DRM30 (LW / MW / SW 150k-30M)", "DRM+ (VHF Band I/II/III 96kHz)" };
    int stdIdx = static_cast<int>(dCfg.standard);
    ImGui::SetNextItemWidth(235.0f);
    if (ImGui::Combo("##DrmStd", &stdIdx, stdItems, IM_ARRAYSIZE(stdItems))) {
        dCfg.standard = static_cast<DrmStandard>(stdIdx);
        dCfg.bandwidthKhz = (dCfg.standard == DrmStandard::DRMPlus) ? 96.0f : 10.0f;
        drmDemod_.setConfig(dCfg);
        drmDemod_.reset();
    }

    ImGui::SameLine();
    if (dCfg.standard == DrmStandard::DRM30) {
        ImGui::SetNextItemWidth(110.0f);
        if (ImGui::InputDouble("Freq (kHz)##Drm", &drmTargetFreqKhz_, 1.0, 5.0, "%.1f")) {
            drmTargetFreqKhz_ = std::max(150.0, std::min(30000.0, drmTargetFreqKhz_));
        }
        ImGui::SameLine();
        if (ImGui::Button("Tune kHz")) {
            drmDemod_.stopPresetScan();
            tuneToFrequency(static_cast<uint32_t>(std::round(drmTargetFreqKhz_ * 1000.0)));
        }
    } else {
        ImGui::SetNextItemWidth(110.0f);
        double vhfMHz = centerFreqMHz_;
        if (ImGui::InputDouble("Freq (MHz)##DrmP", &vhfMHz, 0.1, 1.0, "%.3f")) {
            tuneToFrequency(static_cast<uint32_t>(std::round(std::clamp(vhfMHz, 30.0, 230.0) * 1e6)));
        }
    }

    ImGui::SameLine(0.0f, 12.0f);
    if (!scanning) {
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.10f, 0.55f, 0.25f, 1.0f));
        if (ImGui::Button("SCAN REGION")) {
            sweepEngine_.stopSweep();
            drmDemod_.startPresetScan(dCfg.standard, static_cast<DrmRegion>(drmRegionIdx_));
        }
        ImGui::PopStyleColor();
    } else {
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.75f, 0.18f, 0.18f, 1.0f));
        if (ImGui::Button("STOP SCAN##Drm")) {
            drmDemod_.stopPresetScan();
        }
        ImGui::PopStyleColor();
        ImGui::SameLine();
        ImGui::ProgressBar(drmDemod_.getScanProgress(), ImVec2(120.0f, 0.0f));
    }

    ImGui::SameLine(0.0f, 12.0f);
    ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.3f, 1.0f), "Quick:");
    ImGui::SameLine();
    if (ImGui::Button("9580 RRI")) {
        dCfg.standard = DrmStandard::DRM30; dCfg.bandwidthKhz = 10.0f; drmDemod_.setConfig(dCfg);
        drmTargetFreqKhz_ = 9580.0; tuneToFrequency(9580000);
    }
    ImGui::SameLine();
    if (ImGui::Button("17575 BBC")) {
        dCfg.standard = DrmStandard::DRM30; dCfg.bandwidthKhz = 10.0f; drmDemod_.setConfig(dCfg);
        drmTargetFreqKhz_ = 17575.0; tuneToFrequency(17575000);
    }
    ImGui::SameLine();
    if (ImGui::Button("6095 SW")) {
        dCfg.standard = DrmStandard::DRM30; dCfg.bandwidthKhz = 10.0f; drmDemod_.setConfig(dCfg);
        drmTargetFreqKhz_ = 6095.0; tuneToFrequency(6095000);
    }
    ImGui::SameLine();
    if (ImGui::Button("DRM+ 87.6M")) {
        dCfg.standard = DrmStandard::DRMPlus; dCfg.bandwidthKhz = 96.0f; drmDemod_.setConfig(dCfg);
        tuneToFrequency(87600000);
    }

    // Display live UTC time on the right (essential for shortwave HF broadcast schedules!)
    {
        std::time_t now = std::time(nullptr);
        std::tm utcTm{};
#if defined(_WIN32)
        gmtime_s(&utcTm, &now);
#else
        gmtime_r(&now, &utcTm);
#endif
        ImGui::SameLine(0.0f, 14.0f);
        ImGui::TextColored(ImVec4(0.6f, 0.9f, 1.0f, 1.0f), "UTC %02d:%02d", utcTm.tm_hour, utcTm.tm_min);
    }

    ImGui::Separator();
    ImGui::Spacing();

    float availH = ImGui::GetContentRegionAvail().y;

    // LEFT PANEL: Native DRM Telemetry, Service Selector, Audio Output & Presets
    ImGui::BeginChild("DrmLeftPanel", ImVec2(410.0f, availH), true);

    ImGui::TextColored(ImVec4(0.3f, 0.9f, 1.0f, 1.0f), "NATIVE DRM SYNC & CHANNEL TELEMETRY");
    ImGui::Separator();

    const ImVec4 colOk(0.2f, 1.0f, 0.4f, 1.0f);
    const ImVec4 colOff(0.55f, 0.55f, 0.6f, 1.0f);
    const ImVec4 colWarn(1.0f, 0.55f, 0.25f, 1.0f);

    ImGui::TextColored(snap.stats.timeSyncLocked ? colOk : colOff, "[TIME]");
    ImGui::SameLine();
    ImGui::TextColored(snap.stats.freqSyncLocked ? colOk : colOff, "[FREQ]");
    ImGui::SameLine();
    ImGui::TextColored(snap.stats.frameSyncLocked ? colOk : colOff, "[FRAME]");
    ImGui::SameLine();
    ImGui::TextColored(snap.stats.facValid ? colOk : (snap.stats.ofdmLocked ? colWarn : colOff), "[FAC]");
    ImGui::SameLine();
    ImGui::TextColored(snap.stats.sdcValid ? colOk : colOff, "[SDC]");
    ImGui::SameLine();
    ImGui::TextColored(snap.stats.audioDecoding ? colOk : (snap.stats.mscDecoded ? colWarn : colOff), "[MSC/AUDIO]");

    ImGui::TextColored(ImVec4(1.0f, 0.95f, 0.45f, 1.0f), "Station: %s", snap.stats.serviceLabel.c_str());
    if (!snap.stats.textMessage.empty()) {
        ImGui::TextColored(ImVec4(0.45f, 1.0f, 0.85f, 1.0f), "Text:    %s", snap.stats.textMessage.c_str());
    } else {
        ImGui::TextDisabled("Text:    ---");
    }
    if (!snap.stats.utcTime.empty()) {
        ImGui::Text("UTC:     %s", snap.stats.utcTime.c_str());
    } else {
        ImGui::TextDisabled("UTC:     ---");
    }
    ImGui::Text("Mode:    %s | BW: %.1f kHz (%d carriers)",
        snap.stats.modeName.c_str(), snap.stats.bandwidthKhz, snap.stats.activeCarriers);
    ImGui::Text("MSC/SDC: %s / %s",
        snap.stats.mscModulation.c_str(), snap.stats.sdcModulation.c_str());
    ImGui::Text("Interl:  %s", snap.stats.interleaver.c_str());
    if (snap.stats.streamBitrateKbps > 0.1f) {
        ImGui::Text("Codec:   %s (%.1f kbps)", snap.stats.audioCodec.c_str(), snap.stats.streamBitrateKbps);
    } else {
        ImGui::Text("Codec:   %s", snap.stats.audioCodec.c_str());
    }
    ImGui::Text("RSSI: %.1f | Mesa: %+.1f dB | CP: %.2f | CFO: %+.0f Hz",
        snap.stats.rssiDbfs, snap.stats.shoulderDb, snap.stats.cpCorrelation, snap.stats.cfoHz);

    // Fixed-height status line (always rendered so the left panel never jumps up/down)
    if (snap.stats.audioDecoding) {
        ImGui::TextColored(colOk, "Status:  Decoding native DRM audio");
    } else if (snap.stats.facValid) {
        ImGui::TextColored(ImVec4(1.0f, 0.9f, 0.3f, 1.0f), "Status:  FAC locked (acquiring SDC/MSC...)");
    } else if (snap.stats.ofdmLocked) {
        ImGui::TextColored(colWarn, "Status:  OFDM locked (acquiring FAC...)");
    } else if (snap.stats.shoulderDb < 2.5f) {
        ImGui::TextColored(colWarn, "Status:  Flat noise floor (no DRM mesa)");
    } else {
        ImGui::TextColored(ImVec4(0.45f, 0.85f, 1.0f, 1.0f), "Status:  RF carrier present (checking DRM...)");
    }
    ImGui::TextDisabled("CRC OK: FAC %u/%u | SDC %u | MSC %u | AU %u (err %u)",
        snap.stats.facCrcOkCount,
        snap.stats.facCrcOkCount + snap.stats.facCrcFailCount,
        snap.stats.sdcCrcOkCount,
        snap.stats.mscFramesDecoded,
        snap.stats.audioFramesDecoded,
        snap.stats.audioCrcErrors);

    float drmSnrNorm = std::max(0.0f, std::min(1.0f, snap.stats.snrDb / 28.0f));
    char drmSnrBuf[48];
    std::snprintf(drmSnrBuf, sizeof(drmSnrBuf), "DRM Pilot MER / SNR: %.1f dB", snap.stats.snrDb);
    ImGui::ProgressBar(drmSnrNorm, ImVec2(-1.0f, 0.0f), drmSnrBuf);

    // Decoded DRM Services Table (populated live from FAC + SDC)
    if (!snap.stats.services.empty()) {
        ImGui::Spacing();
        ImGui::TextColored(ImVec4(0.3f, 1.0f, 0.6f, 1.0f), "DECODED DRM SERVICES (CLICK TO LISTEN)");
        for (const auto& svc : snap.stats.services) {
            bool isSel = (dCfg.selectedServiceIndex == svc.shortId);
            char sLbl[160];
            std::snprintf(sLbl, sizeof(sLbl), "[%d] %s | %s (%.1f kbps) [%s / %s]",
                svc.shortId, svc.label.c_str(), svc.audioCodec.c_str(),
                svc.bitrateKbps, svc.language.c_str(), svc.programType.c_str());
            if (ImGui::Selectable(sLbl, isSel)) {
                dCfg.selectedServiceIndex = svc.shortId;
                drmDemod_.setConfig(dCfg);
            }
        }
    }

    ImGui::Spacing();
    ImGui::Separator();

    // HF Direct Sampling & Upconverter LO Controls (critical for real RTL-SDR DRM30!)
    ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.25f, 1.0f), "HF FRONT-END (RTL-SDR DRM30)");

    const char* dsItems[] = { "Off (Standard VHF/UHF / V4)", "I-ADC Direct Sampling", "Q-ADC Direct Sampling (V3 HF)" };
    if (ImGui::Combo("Direct Sampling", &directSamplingMode_, dsItems, IM_ARRAYSIZE(dsItems))) {
        config_.directSampling = directSamplingMode_;
        if (sdrDevice_ && sdrDevice_->isRunning()) {
            sdrDevice_->setDirectSampling(directSamplingMode_);
        }
    }

    const char* upconvItems[] = { "None (0 MHz)", "SpyVerter (+120.0 MHz)", "Ham It Up (+125.0 MHz)", "Custom Offset" };
    if (ImGui::Combo("Upconverter LO", &drmUpconvPresetIdx_, upconvItems, IM_ARRAYSIZE(upconvItems))) {
        if (drmUpconvPresetIdx_ == 0) upconverterMHz_ = 0.0;
        else if (drmUpconvPresetIdx_ == 1) upconverterMHz_ = 120.0;
        else if (drmUpconvPresetIdx_ == 2) upconverterMHz_ = 125.0;
        config_.upconverterOffsetHz = static_cast<int64_t>(std::llround(upconverterMHz_ * 1e6));
        if (sdrDevice_ && sdrDevice_->isRunning()) {
            connectDevice();
        }
    }
    if (drmUpconvPresetIdx_ == 3) {
        if (ImGui::InputDouble("Custom LO (MHz)", &upconverterMHz_, 1.0, 10.0, "%.3f")) {
            config_.upconverterOffsetHz = static_cast<int64_t>(std::llround(upconverterMHz_ * 1e6));
            if (sdrDevice_ && sdrDevice_->isRunning()) connectDevice();
        }
    }

    ImGui::Spacing();
    ImGui::Separator();

    // DRM Demod Parameters
    ImGui::TextColored(ImVec4(0.3f, 0.9f, 1.0f, 1.0f), "NATIVE DRM DEMODULATOR & AUDIO DECODER");

    const char* robModes[] = { "Auto-Detect (A/B/C/D/E)", "Mode A (Gaussian)", "Mode B (Shortwave)", "Mode C (Multipath)", "Mode D (NVIS)", "Mode E (DRM+ VHF)" };
    int robIdx = static_cast<int>(dCfg.mode);
    if (ImGui::Combo("Robustness Mode", &robIdx, robModes, IM_ARRAYSIZE(robModes))) {
        dCfg.mode = static_cast<DrmRobustnessMode>(robIdx);
        drmDemod_.setConfig(dCfg);
    }

    if (dCfg.standard == DrmStandard::DRM30) {
        const char* bwItems[] = { "4.5 kHz (Half)", "5.0 kHz (Half)", "9.0 kHz (MW/LW)", "10.0 kHz (SW Std)", "18.0 kHz (Wide)", "20.0 kHz (Wide)" };
        static const float bwVals[] = { 4.5f, 5.0f, 9.0f, 10.0f, 18.0f, 20.0f };
        if (ImGui::Combo("Channel BW", &drmBwIdx_, bwItems, IM_ARRAYSIZE(bwItems))) {
            dCfg.bandwidthKhz = bwVals[drmBwIdx_];
            drmDemod_.setConfig(dCfg);
        }
    }

    float fineHz = static_cast<float>(dCfg.fineOffsetHz);
    if (ImGui::SliderFloat("Fine Trim (Hz)", &fineHz, -5000.0f, 5000.0f, "%+.0f Hz")) {
        dCfg.fineOffsetHz = static_cast<double>(fineHz);
        drmDemod_.setConfig(dCfg);
    }
    if (ImGui::Checkbox("Auto AFC##Drm", &dCfg.autoAfc)) drmDemod_.setConfig(dCfg);
    ImGui::SameLine();
    if (ImGui::Checkbox("Invert I/Q (V3 >14.4M)", &dCfg.invertIq)) drmDemod_.setConfig(dCfg);

    const char* audioModes[] = {
        "Native In-App DRM Audio (FDK-AAC)",
        "12 kHz-IF Output (Dream DRM / VB-Cable)",
        "Baseband AM Monitor (Speakers)"
    };
    int amIdx = static_cast<int>(dCfg.audioMode);
    if (ImGui::Combo("Audio Output", &amIdx, audioModes, IM_ARRAYSIZE(audioModes))) {
        dCfg.audioMode = static_cast<DrmAudioMode>(amIdx);
        drmDemod_.setConfig(dCfg);
    }

    // Audio Device Selector right inside DRM tab
    if (!audioDevices_.empty()) {
        std::vector<const char*> devNames;
        devNames.reserve(audioDevices_.size());
        for (const auto& d : audioDevices_) devNames.push_back(d.name.c_str());
        ImGui::Combo("Win Audio Dev", &selectedAudioDeviceListIdx_, devNames.data(), static_cast<int>(devNames.size()));
    }

    if (ImGui::Checkbox("Enable DRM Audio Output", &dCfg.audioEnabled)) drmDemod_.setConfig(dCfg);
    if (dCfg.audioEnabled) {
        float volPct = dCfg.volume * 100.0f;
        if (ImGui::SliderFloat("Volume##Drm", &volPct, 0.0f, 100.0f, "%.0f%%")) {
            dCfg.volume = std::clamp(volPct / 100.0f, 0.0f, 1.0f);
            drmDemod_.setConfig(dCfg);
        }
    }

    if (selectedSource_ != 2 && dCfg.standard == DrmStandard::DRM30 && centerFreqMHz_ < 24.0 &&
        directSamplingMode_ == 0 && std::abs(upconverterMHz_) < 0.01) {
        ImGui::TextWrapped("HF Tip: RTL-SDR V3 requires Q-ADC Direct Sampling (or an Upconverter) below 24 MHz. RTL-SDR Blog V4 tunes HF natively with Direct Sampling Off.");
    }

    ImGui::Spacing();
    ImGui::Separator();

    // Regional DRM30 / DRM+ Broadcast Presets
    ImGui::TextColored(ImVec4(0.3f, 1.0f, 0.6f, 1.0f), "REGIONAL DRM BROADCAST LIST");
    const char* regionItems[] = {
        "Middle East / MENA",
        "Europe",
        "Asia-Pacific",
        "Americas",
        "DRM+ VHF (All Regions)",
        "All Regions"
    };
    ImGui::SetNextItemWidth(-1.0f);
    ImGui::Combo("##DrmRegion", &drmRegionIdx_, regionItems, IM_ARRAYSIZE(regionItems));

    const auto& presets = DrmDemod::getPresets();
    DrmRegion selRegion = static_cast<DrmRegion>(drmRegionIdx_);

    // Show currently tuned station details if it matches a preset
    for (const auto& p : presets) {
        if (std::abs(centerFreqMHz_ - (p.freqHz / 1e6)) < 0.002) {
            ImGui::TextColored(ImVec4(1.0f, 0.9f, 0.45f, 1.0f), "%s (%s, %s)", p.name, p.site, p.powerKw);
            ImGui::TextDisabled("%s", p.notes);
            break;
        }
    }

    auto scanRes = drmDemod_.getScanResults();
    float presetListH = scanRes.empty() ? 0.0f : 190.0f;

    ImGui::BeginChild("DrmPresetList", ImVec2(0, presetListH), true);
    if (ImGui::BeginTable("DrmPresetTable", 4,
            ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_ScrollY | ImGuiTableFlags_Resizable)) {
        ImGui::TableSetupScrollFreeze(0, 1);
        ImGui::TableSetupColumn("Freq",    ImGuiTableColumnFlags_WidthFixed, 68.0f);
        ImGui::TableSetupColumn("Station", ImGuiTableColumnFlags_WidthStretch);
        ImGui::TableSetupColumn("Site",    ImGuiTableColumnFlags_WidthFixed, 95.0f);
        ImGui::TableSetupColumn("Pwr",     ImGuiTableColumnFlags_WidthFixed, 44.0f);
        ImGui::TableHeadersRow();

        for (size_t i = 0; i < presets.size(); ++i) {
            const auto& p = presets[i];
            if (selRegion != DrmRegion::AllRegions && p.region != selRegion) continue;

            bool isCur = (std::abs(centerFreqMHz_ - (p.freqHz / 1e6)) < 0.002);
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0);

            char freqLbl[32];
            if (p.standard == DrmStandard::DRM30) {
                std::snprintf(freqLbl, sizeof(freqLbl), "%u kHz##p%zu", p.freqHz / 1000u, i);
            } else {
                std::snprintf(freqLbl, sizeof(freqLbl), "%.1f M##p%zu", p.freqHz / 1e6, i);
            }

            if (ImGui::Selectable(freqLbl, isCur, ImGuiSelectableFlags_SpanAllColumns)) {
                drmDemod_.stopPresetScan();
                dCfg.standard = p.standard;
                dCfg.bandwidthKhz = p.bandwidthKhz;
                drmDemod_.setConfig(dCfg);
                if (p.standard == DrmStandard::DRM30) drmTargetFreqKhz_ = p.freqHz / 1000.0;
                tuneToFrequency(p.freqHz);
            }
            if (ImGui::IsItemHovered()) {
                ImGui::BeginTooltip();
                ImGui::Text("%s", p.name);
                ImGui::Text("Freq: %.1f kHz (%s) | BW: %.1f kHz", p.freqHz / 1000.0, p.bandLabel, p.bandwidthKhz);
                ImGui::Text("Site: %s | Power: %s", p.site, p.powerKw);
                ImGui::TextColored(ImVec4(0.5f, 1.0f, 0.7f, 1.0f), "%s", p.notes);
                ImGui::EndTooltip();
            }

            ImGui::TableSetColumnIndex(1);
            ImGui::TextUnformatted(p.name);
            ImGui::TableSetColumnIndex(2);
            ImGui::TextDisabled("%s", p.site);
            ImGui::TableSetColumnIndex(3);
            ImGui::TextDisabled("%s", p.powerKw);
        }
        ImGui::EndTable();
    }
    ImGui::EndChild();

    if (!scanRes.empty()) {
        ImGui::Spacing();
        ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.3f, 1.0f), "REGIONAL SCAN RESULTS (%zu)", scanRes.size());
        ImGui::BeginChild("DrmScanResList", ImVec2(0, 0), true);
        for (size_t i = 0; i < scanRes.size(); ++i) {
            const auto& r = scanRes[i];
            char rLbl[160];
            std::snprintf(rLbl, sizeof(rLbl), "%s %.0f kHz | %.0f dBFS | CP %.2f | %s##sr%zu",
                r.facValid ? "[FAC]" : (r.ofdmLocked ? "[OFDM]" : "[ -- ]"),
                r.freqHz / 1000.0, r.rssiDbfs, r.cpCorrelation,
                r.facValid ? r.decodedLabel.c_str() : r.label.c_str(), i);
            if (r.facValid) ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.2f, 1.0f, 0.45f, 1.0f));
            else if (r.ofdmLocked) ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 0.85f, 0.3f, 1.0f));
            if (ImGui::Selectable(rLbl)) {
                dCfg.standard = r.standard;
                dCfg.bandwidthKhz = (r.standard == DrmStandard::DRMPlus) ? 96.0f : 10.0f;
                drmDemod_.setConfig(dCfg);
                if (r.standard == DrmStandard::DRM30) drmTargetFreqKhz_ = r.freqHz / 1000.0;
                tuneToFrequency(r.freqHz);
            }
            if (r.facValid || r.ofdmLocked) ImGui::PopStyleColor();
        }
        ImGui::EndChild();
    }

    ImGui::EndChild();
    ImGui::SameLine();

    // RIGHT PANEL: Zoomed DRM Spectrum + QAM Constellation + Mode Correlation & IF Scope
    ImGui::BeginChild("DrmRightPlots", ImVec2(0, availH), false);
    float rw = ImGui::GetContentRegionAvail().x;
    float rh = ImGui::GetContentRegionAvail().y;

    float topH = rh * 0.46f;
    const char* specTitle = (dCfg.standard == DrmStandard::DRMPlus)
        ? "DRM+ Channel Spectrum (+/- 96 kHz Span, 96 kHz Mode E Mask)"
        : "DRM30 Channel Spectrum (+/- 24 kHz Span, Rectangular OFDM Mask)";
    if (ImPlot::BeginPlot(specTitle, ImVec2(rw, topH))) {
        ImPlot::SetupAxes("Offset from Tuned Center (kHz)", "Power (dBFS)");
        double maxSpan = (dCfg.standard == DrmStandard::DRMPlus) ? 96.0 : 24.0;
        ImPlot::SetupAxesLimits(-maxSpan, maxSpan, -110.0, 0.0, ImPlotCond_Always);

        if (!snap.specFreqKhz.empty()) {
            ImPlotSpec fillSpec; fillSpec.FillColor = ImVec4(0.2f, 1.0f, 0.55f, 0.22f);
            ImPlot::PlotShaded("##DrmFill", snap.specFreqKhz.data(), snap.specPowerDbfs.data(),
                static_cast<int>(snap.specFreqKhz.size()), -115.0, fillSpec);

            ImPlotSpec lineSpec; lineSpec.LineColor = ImVec4(0.2f, 1.0f, 0.55f, 1.0f); lineSpec.LineWeight = 1.7f;
            ImPlot::PlotLine("DRM OFDM", snap.specFreqKhz.data(), snap.specPowerDbfs.data(),
                static_cast<int>(snap.specFreqKhz.size()), lineSpec);

            double halfBw = static_cast<double>(snap.stats.bandwidthKhz) * 0.5;
            double edges[2] = { -halfBw, halfBw };
            ImPlotSpec eSpec; eSpec.LineColor = ImVec4(1.0f, 0.45f, 0.15f, 0.9f); eSpec.LineWeight = 1.6f;
            ImPlot::PlotInfLines("Channel Mask", edges, 2, eSpec);
        }
        ImPlot::EndPlot();
    }

    ImGui::Spacing();
    float botH = ImGui::GetContentRegionAvail().y;

    float constW = rw * 0.44f;
    if (ImPlot::BeginPlot("DRM QAM Constellation (MSC/FAC)", ImVec2(constW, botH), ImPlotFlags_Equal | ImPlotFlags_NoLegend)) {
        ImPlot::SetupAxes("I", "Q");
        ImPlot::SetupAxesLimits(-1.5, 1.5, -1.5, 1.5, ImPlotCond_Always);
        if (!snap.constI.empty()) {
            ImPlotSpec scSpec;
            scSpec.Marker = ImPlotMarker_Circle;
            scSpec.MarkerSize = 3.0f;
            scSpec.MarkerFillColor = ImVec4(1.0f, 0.85f, 0.15f, 0.9f);
            scSpec.MarkerLineColor = ImVec4(1.0f, 0.85f, 0.15f, 0.9f);
            ImPlot::PlotScatter("QAM", snap.constI.data(), snap.constQ.data(), static_cast<int>(snap.constI.size()), scSpec);
        }
        ImPlot::EndPlot();
    }

    ImGui::SameLine();

    ImGui::BeginChild("DrmRightSubPlots", ImVec2(0, botH), false);
    float subH = (botH - 8.0f) * 0.5f;

    // Cyclic Prefix Auto-Detect Mode Bar Chart
    if (ImPlot::BeginPlot("Robustness Mode CP Autocorrelation (A / B / C / D / E)", ImVec2(-1.0f, subH), ImPlotFlags_NoLegend)) {
        static const double xs[5] = { 0, 1, 2, 3, 4 };
        static const char* xLabels[5] = { "Mode A", "Mode B", "Mode C", "Mode D", "Mode E" };
        ImPlot::SetupAxes(nullptr, "CP Corr");
        ImPlot::SetupAxisTicks(ImAxis_X1, xs, 5, xLabels);
        ImPlot::SetupAxesLimits(-0.6, 4.6, 0.0, 1.05, ImPlotCond_Always);

        double vals[5] = { 0, 0, 0, 0, 0 };
        for (size_t i = 0; i < 5 && i < snap.cpCorrMetric.size(); ++i) {
            vals[i] = static_cast<double>(snap.cpCorrMetric[i]);
        }
        ImPlotSpec barSpec; barSpec.FillColor = ImVec4(0.15f, 0.78f, 0.95f, 0.85f);
        ImPlot::PlotBars("Mode Corr", xs, vals, 5, 0.55, barSpec);
        ImPlot::EndPlot();
    }

    // Native DRM Audio / 12 kHz-IF Scope
    const char* waveTitle = (dCfg.audioMode == DrmAudioMode::NativeDrmAudio)
        ? "Native Decoded DRM Audio Waveform (FDK-AAC 48 kHz PCM)"
        : "DRM 12 kHz-IF / Monitor Audio Output Scope";
    if (ImPlot::BeginPlot(waveTitle, ImVec2(-1.0f, subH), ImPlotFlags_NoLegend)) {
        ImPlot::SetupAxes(nullptr, nullptr, ImPlotAxisFlags_NoTickLabels, ImPlotAxisFlags_NoTickLabels);
        ImPlot::SetupAxesLimits(0.0, static_cast<double>(snap.ifAudioWave.size()), -1.05, 1.05, ImPlotCond_Always);
        if (!snap.ifAudioWave.empty()) {
            ImPlotSpec wSpec; wSpec.LineColor = ImVec4(0.25f, 1.0f, 0.6f, 1.0f); wSpec.LineWeight = 1.5f;
            ImPlot::PlotLine("IF", snap.ifAudioWave.data(), static_cast<int>(snap.ifAudioWave.size()), 1.0, 0.0, wSpec);
        }
        ImPlot::EndPlot();
    }

    ImGui::EndChild();
    ImGui::EndChild();
}

void MainWindow::renderDiagnosticsTab() {
    SdrStats stats = sdrDevice_ ? sdrDevice_->getStats() : SdrStats{};

    ImGui::TextColored(ImVec4(0.2f, 0.85f, 1.0f, 1.0f), "RTL-SDR WINDOWS DEVICE, USB & AUDIO DIAGNOSTICS");
    ImGui::Separator();
    ImGui::Spacing();

    ImGui::Text("Active Source:        %s", stats.deviceName.c_str());
    ImGui::Text("Tuner Chip:           %s", stats.tunerType.c_str());
    ImGui::Text("Connection Status:    %s", stats.connected ? "CONNECTED" : "DISCONNECTED");
    ImGui::Text("Tuned RF Frequency:   %.4f MHz (LO Offset: %+.3f MHz)", centerFreqMHz_, upconverterMHz_);
    ImGui::Text("Sample Rate:          %.3f MSPS", config_.sampleRateHz / 1e6);
    ImGui::Text("Total Bytes Received: %llu bytes (%.2f MB)",
        static_cast<unsigned long long>(stats.bytesReceived),
        static_cast<double>(stats.bytesReceived) / (1024.0 * 1024.0));
    ImGui::Text("Stream Throughput:    %.2f KB/s (%.2f Mbit/s)",
        stats.currentKBytesPerSec, (stats.currentKBytesPerSec * 8.0f) / 1024.0f);

    ImGui::Spacing();
    ImGui::Separator();
    ImGui::TextColored(ImVec4(0.3f, 1.0f, 0.6f, 1.0f), "WINDOWS LOCAL USB DRIVER STATUS (rtlsdr.dll)");
    ImGui::Text("Driver Status: %s", RtlUsbDevice::getDriverStatus().c_str());
    auto usbDevs = RtlUsbDevice::listDevices();
    if (!usbDevs.empty()) {
        for (const auto& d : usbDevs) {
            ImGui::BulletText("%s", d.c_str());
        }
    }
    if (ImGui::Checkbox("Enable Bias-Tee (+4.5V for LNA / Active Antenna)", &biasTee_)) {
        config_.biasTee = biasTee_;
        if (sdrDevice_ && sdrDevice_->isRunning()) sdrDevice_->setBiasTee(biasTee_);
    }

    ImGui::Spacing();
    ImGui::Separator();
    ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.3f, 1.0f), "WINDOWS AUDIO OUTPUT ROUTING (WINMM / VB-CABLE)");
    if (!audioDevices_.empty()) {
        std::vector<const char*> names;
        names.reserve(audioDevices_.size());
        for (const auto& d : audioDevices_) names.push_back(d.name.c_str());
        ImGui::SetNextItemWidth(380.0f);
        ImGui::Combo("Playback Device", &selectedAudioDeviceListIdx_, names.data(), static_cast<int>(names.size()));
        ImGui::SameLine();
        if (ImGui::Button("Refresh Audio Devices")) refreshAudioDevices();
    }

    ImGui::Spacing();
    ImGui::Separator();
    ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.3f, 1.0f), "WINDOWS SETUP GUIDE (LOCAL USB, rtl_tcp & NATIVE DRM):");
    ImGui::BulletText("Local USB RTL-SDR on Windows: Install WinUSB driver using Zadig (Bulk-In, Interface 0),");
    ImGui::Indent();
    ImGui::TextDisabled("then place Osmocom 64-bit rtlsdr.dll + libusb-1.0.dll in the same folder as RtlSdrTvSpectrum.exe.");
    ImGui::Unindent();
    ImGui::BulletText("Remote or Local rtl_tcp: Run 'rtl_tcp.exe -a 127.0.0.1 -p 1234' (or on a Raspberry Pi),");
    ImGui::Indent();
    ImGui::TextDisabled("select 'rtl_tcp Network' in the top bar, enter host/port, and click CONNECT.");
    ImGui::Unindent();
    ImGui::BulletText("Native In-App DRM30 / DRM+ Audio (ETSI ES 201 980 + FDK-AAC): Leave Audio Output on 'Native In-App DRM Audio',");
    ImGui::Indent();
    ImGui::TextDisabled("enable 'Enable DRM Audio Output', and tune a DRM30 (HF Direct Sampling/Upconverter) or DRM+ VHF broadcast.");
    ImGui::TextDisabled("Optional: Switch Audio Output to '12 kHz-IF Output' + VB-Cable to bridge to external Dream DRM if desired.");
    ImGui::Unindent();
    ImGui::BulletText("Offline Verification: Use 'Synthetic Multi-Band RF Gen' to test PAL TV (175.25M), FM (98M),");
    ImGui::Indent();
    ImGui::TextDisabled("DAB+ Mode I (5A / 11C / 12B), DRM30 Mode B (6095 / 9580 / 15220 kHz), and DRM+ Mode E (87.6 / 107.9 MHz).");
    ImGui::Unindent();
}

} // namespace RTLSDR
