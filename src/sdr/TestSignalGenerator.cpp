#include "TestSignalGenerator.hpp"
#include "dsp/Fft.hpp"
#include "dsp/DabDemod.hpp"
#include "dsp/drm/DrmTables.hpp"
#include "dsp/drm/DrmFec.hpp"
#include "dsp/drm/DrmChannels.hpp"

#define STB_IMAGE_IMPLEMENTATION
#include <stb_image.h>

#include <cmath>
#include <chrono>
#include <cstdlib>
#include <algorithm>
#include <cstring>

namespace RTLSDR {

static constexpr double kGenPi = 3.14159265358979323846;

TestSignalGenerator::TestSignalGenerator() {
    initPM5544Testcard();
    initDabModeIFrame();
    initDrmOfdmFrames();
}

TestSignalGenerator::~TestSignalGenerator() {
    close();
}

bool TestSignalGenerator::open(const SdrConfig& config) {
    close();
    {
        std::lock_guard<std::mutex> lock(configMutex_);
        config_ = config;
    }

    {
        std::lock_guard<std::mutex> lock(statsMutex_);
        stats_.connected = true;
        stats_.deviceName = "Synthetic Multi-Standard RF Generator (TV / AM-FM / DAB+ / DRM)";
        stats_.tunerType = "Simulated RTL2832U / R820T2";
        stats_.bytesReceived = 0;
        stats_.currentKBytesPerSec = static_cast<float>(config.sampleRateHz * 2) / 1024.0f;
    }

    shouldStop_ = false;
    isRunning_ = true;
    workerThread_ = std::thread(&TestSignalGenerator::generatorThreadLoop, this);
    return true;
}

void TestSignalGenerator::close() {
    shouldStop_ = true;
    if (workerThread_.joinable()) {
        workerThread_.join();
    }
    isRunning_ = false;

    std::lock_guard<std::mutex> lock(statsMutex_);
    stats_.connected = false;
    stats_.currentKBytesPerSec = 0.0f;
}

void TestSignalGenerator::setFrequency(uint32_t frequencyHz) {
    std::lock_guard<std::mutex> lock(configMutex_);
    config_.frequencyHz = frequencyHz;
}

void TestSignalGenerator::setSampleRate(uint32_t sampleRateHz) {
    std::lock_guard<std::mutex> lock(configMutex_);
    config_.sampleRateHz = sampleRateHz;
}

void TestSignalGenerator::setGain(int gainTenthsDb) {
    std::lock_guard<std::mutex> lock(configMutex_);
    config_.tunerGainTenthsDb = gainTenthsDb;
}

void TestSignalGenerator::setTunerAgc(bool enable) {
    std::lock_guard<std::mutex> lock(configMutex_);
    config_.tunerAgc = enable;
}

void TestSignalGenerator::setRtlAgc(bool enable) {
    std::lock_guard<std::mutex> lock(configMutex_);
    config_.rtlAgc = enable;
}

void TestSignalGenerator::setFrequencyCorrection(int ppm) {
    std::lock_guard<std::mutex> lock(configMutex_);
    config_.frequencyCorrectionPpm = ppm;
}

void TestSignalGenerator::setDirectSampling(int mode) {
    std::lock_guard<std::mutex> lock(configMutex_);
    config_.directSampling = mode;
}

SdrStats TestSignalGenerator::getStats() const {
    std::lock_guard<std::mutex> lock(statsMutex_);
    return stats_;
}

void TestSignalGenerator::setPatternType(TestPatternType type) {
    patternType_ = type;
}

TestPatternType TestSignalGenerator::getPatternType() const {
    return patternType_.load();
}

bool TestSignalGenerator::loadCustomImage(const std::string& filePath) {
    int w = 0, h = 0, comp = 0;
    unsigned char* data = stbi_load(filePath.c_str(), &w, &h, &comp, 1);
    if (!data) {
        std::lock_guard<std::mutex> lock(customImageMutex_);
        customImageInfo_ = "Error loading: " + filePath;
        return false;
    }

    {
        std::lock_guard<std::mutex> lock(customImageMutex_);
        customWidth_ = w;
        customHeight_ = h;
        customImage_.assign(data, data + (w * h));
        customImageInfo_ = "Loaded (" + std::to_string(w) + "x" + std::to_string(h) + ")";
        patternType_ = TestPatternType::CUSTOM_IMAGE;
    }

    stbi_image_free(data);
    return true;
}

std::string TestSignalGenerator::getLoadedImageInfo() const {
    std::lock_guard<std::mutex> lock(const_cast<std::mutex&>(customImageMutex_));
    return customImageInfo_;
}

void TestSignalGenerator::setNoiseLevel(float noisePct) {
    noiseLevel_ = std::max(0.0f, std::min(1.0f, noisePct));
}

float TestSignalGenerator::getNoiseLevel() const {
    return noiseLevel_.load();
}

// Synthesize ETSI EN 300 401 DAB Mode I OFDM frame @ 2.048 MSPS:
// Null symbol (2656 samples) + PRS (2552 samples) + 24 DQPSK OFDM symbols (2552 samples each)
void TestSignalGenerator::initDabModeIFrame() {
    constexpr size_t kN = 2048;
    constexpr size_t kGuard = 504;
    constexpr size_t kNull = 2656;
    constexpr size_t kDataSyms = 24;

    FastFft ifft(kN);
    ifft.setWindow(FftWindow::Rectangular);

    dabFrame2048_.clear();
    dabFrame2048_.reserve(kNull + (1 + kDataSyms) * (kN + kGuard));

    // 1. Null symbol (near-zero amplitude, -30 dB residual)
    for (size_t i = 0; i < kNull; ++i) {
        dabFrame2048_.emplace_back(0.002f, -0.002f);
    }

    // 2. Phase Reference Symbol (PRS) from ETSI EN 300 401 table
    const auto& prsFreq = DabDemod::getModeIPrsFreq();
    std::vector<std::complex<float>> curFreq = prsFreq;

    auto appendOfdmSymbol = [&](const std::vector<std::complex<float>>& freqBins) {
        std::vector<std::complex<float>> timeSym = freqBins;
        ifft.transform(timeSym, true);
        // Scale time-domain OFDM RMS to ~0.26 (plenty of crest factor headroom)
        const float scale = 14.0f;
        // Cyclic prefix: last kGuard samples
        for (size_t i = kN - kGuard; i < kN; ++i) {
            dabFrame2048_.push_back(timeSym[i] * scale);
        }
        for (size_t i = 0; i < kN; ++i) {
            dabFrame2048_.push_back(timeSym[i] * scale);
        }
    };

    appendOfdmSymbol(curFreq);

    // 3. 24 Differential QPSK symbols (each carrier rotated by +/-45 or +/-135 deg)
    uint32_t rng = 0x13579BDFu;
    auto nextRand = [&rng]() -> uint32_t {
        rng = rng * 1664525u + 1013904223u;
        return rng;
    };

    const float invSqrt2 = 0.70710678f;
    const std::complex<float> dqpskSteps[4] = {
        {  invSqrt2,  invSqrt2 },
        { -invSqrt2,  invSqrt2 },
        { -invSqrt2, -invSqrt2 },
        {  invSqrt2, -invSqrt2 }
    };

    for (size_t s = 0; s < kDataSyms; ++s) {
        for (int k = -768; k <= 768; ++k) {
            if (k == 0) continue;
            size_t bin = (k >= 0) ? static_cast<size_t>(k) : static_cast<size_t>(kN + k);
            curFreq[bin] *= dqpskSteps[(nextRand() >> 24) & 3];
        }
        appendOfdmSymbol(curFreq);
    }
}

// Synthesize 100% standards-compliant ETSI ES 201 980 DRM30 Mode B (10 kHz @ 48 kHz)
// and DRM+ Mode E (96 kHz @ 192 kHz) superframes with real pilots, FAC, SDC, MSC,
// Clause 6.5 Text Messages, and Fraunhofer FDK-AAC encoded audio!
void TestSignalGenerator::initDrmOfdmFrames() {
    auto bytesToBitsMsb = [](const std::vector<uint8_t>& bytes, int totalBits) {
        std::vector<uint8_t> bits(static_cast<size_t>(totalBits), 0);
        for (size_t i = 0; i < bytes.size(); ++i) {
            for (int b = 0; b < 8; ++b) {
                size_t idx = i * 8 + static_cast<size_t>(b);
                if (idx < bits.size()) {
                    bits[idx] = static_cast<uint8_t>((bytes[i] >> (7 - b)) & 1u);
                }
            }
        }
        return bits;
    };

    // Helper: generate pleasant seamless looping harmonic chord audio @ 24 kHz
    auto synthMelody24k = [](size_t totalSamples, double baseFreqHz) {
        std::vector<float> pcm(totalSamples, 0.0f);
        const double sr = 24000.0;
        // Choose exact integer cycles over totalSamples for click-free loop wrap-around
        const double dur = static_cast<double>(totalSamples) / sr;
        double f1 = std::round(baseFreqHz * dur) / dur;
        double f2 = std::round((baseFreqHz * 1.25) * dur) / dur;  // Major third
        double f3 = std::round((baseFreqHz * 1.50) * dur) / dur;  // Perfect fifth
        double fMod = std::round(1.0 * dur) / dur;                // Gentle 1 Hz swell
        for (size_t i = 0; i < totalSamples; ++i) {
            double t = static_cast<double>(i) / sr;
            double env = 0.65 + 0.30 * std::sin(2.0 * kGenPi * fMod * t);
            double s = 0.42 * std::sin(2.0 * kGenPi * f1 * t)
                     + 0.30 * std::sin(2.0 * kGenPi * f2 * t)
                     + 0.22 * std::sin(2.0 * kGenPi * f3 * t);
            pcm[i] = static_cast<float>(0.45 * env * s);
        }
        return pcm;
    };

    // ========================================================================
    // 1. DRM30 Mode B (specOcc=3, 10 kHz BW, Tu=1024, Tg=256 @ 48 kHz)
    //    3 Superframes = 9 Logical Frames = 135 OFDM Symbols = 3.6 seconds
    //    16-QAM SM EEP (protB=0 -> 582 bytes/frame = 11.64 kbps), Short Interleaver (D=1)
    // ========================================================================
    {
        constexpr Drm::Mode kMode = Drm::Mode::B;
        constexpr int kSpecOcc = 3;
        constexpr int kMscMode = 3; // 16-QAM SM
        constexpr int kSdcMode = 1; // 4-QAM R=1/2
        constexpr int kProtB   = 0; // EEP 1/3, 2/3
        constexpr int kNumSuperframes = 3;
        constexpr int kFramesPerSf = 3;
        constexpr int kTotalFrames = kNumSuperframes * kFramesPerSf; // 9 logical frames = 3.6 s
        constexpr int kN = 1024;
        constexpr int kG = 256;

        int nMux = 0, nLoss = 0;
        Drm::getMscCellCounts(kMode, kSpecOcc, nMux, nLoss);
        auto mscParams = Drm::computeMscParams(kMode, kSpecOcc, kMscMode, 0, kProtB, 0);
        const int frameBytes = mscParams.lMux / 8; // 582 bytes
        const int audioBytes = frameBytes - 4;     // 578 bytes (last 4 bytes = Text Message)

        // Build SDC (identical for every Frame 0)
        Drm::SdcData sdc;
        sdc.afsIndex = 1;
        sdc.hasMuxDesc = true;
        sdc.protLevelA = 0;
        sdc.protLevelB = kProtB;
        sdc.numStreams = 1;
        sdc.streams[0].bytesPartA = 0;
        sdc.streams[0].bytesPartB = frameBytes;
        sdc.services[0].hasLabel = true;
        sdc.services[0].label = "DRM30 SW LIVE";
        sdc.services[0].isoLanguage = "eng";
        sdc.services[0].isoCountry = "gb";
        sdc.hasTime = true;
        sdc.year = 2026; sdc.month = 11; sdc.day = 28; sdc.hour = 12; sdc.minute = 0;
        sdc.audio[0].valid = true;
        sdc.audio[0].shortId = 0;
        sdc.audio[0].streamId = 0;
        sdc.audio[0].audioCoding = 0;     // AAC
        sdc.audio[0].sbrFlag = false;
        sdc.audio[0].audioMode = 0;       // Mono
        sdc.audio[0].samplingRateIdx = 3; // 24 kHz
        sdc.audio[0].sampleRateHz = 24000;
        sdc.audio[0].textFlag = true;
        sdc.audio[0].enhancementFlag = false;
        sdc.audio[0].coderField = 0x1F;   // Internal AAC-LC 960 test profile
        auto sdcBits = Drm::buildSdcBits(kMode, kSpecOcc, kSdcMode, sdc);
        auto sdcCells = Drm::encodeSdcCells(kMode, kSpecOcc, kSdcMode, sdcBits);

        // Encode 9 x 10-frame melodic audio superframes via vendored Fraunhofer FDK-AAC
        auto melody = synthMelody24k(static_cast<size_t>(kTotalFrames * 10240), 440.0);
        Drm::DrmTestAudioEncoder aacEnc;
        aacEnc.init(24000, 8400, audioBytes);

        // Build Clause 6.5 Text Message stream (padded with 0xFF idle chunks to 9 * 4 = 36 bytes)
        auto txtStream = Drm::encodeTextMessageStream("DRM30 FDK-AAC SW", false);
        while (txtStream.size() < static_cast<size_t>(kTotalFrames * 4)) {
            txtStream.push_back(0xFF);
        }

        // Encode all 9 logical MSC frames + cell interleaver (short D=1)
        Drm::MscCellInterleaver cellInterl;
        cellInterl.configure(nMux, false, 1);

        std::vector<std::vector<std::complex<float>>> txMscFrames(kTotalFrames);
        for (int f = 0; f < kTotalFrames; ++f) {
            std::vector<uint8_t> audioSf;
            aacEnc.encodeSuperFrame(melody.data() + static_cast<size_t>(f * 10240), 10240, 10, audioBytes, audioSf);
            audioSf.resize(static_cast<size_t>(audioBytes), 0);
            for (int b = 0; b < 4; ++b) {
                audioSf.push_back(txtStream[static_cast<size_t>(f * 4 + b)]);
            }
            auto mscBits = bytesToBitsMsb(audioSf, mscParams.lMux);
            auto mscCells = Drm::encodeMscCells(mscParams, mscBits);
            txMscFrames[static_cast<size_t>(f)] = cellInterl.process(mscCells);
        }

        // Assemble OFDM transmission superframes -> 1024-pt IFFT + 256-sample CP
        FastFft ifft(kN);
        ifft.setWindow(FftWindow::Rectangular);
        drm30Frame48k_.clear();
        drm30Frame48k_.reserve(static_cast<size_t>(kTotalFrames * 15 * (kN + kG)));

        const std::complex<float> kDummyCell(0.70710678f, 0.70710678f);
        const float timeScale = 16.5f; // Yields time-domain RMS ~ 0.245

        for (int sf = 0; sf < kNumSuperframes; ++sf) {
            // Concatenate M_TF * nMux + nLoss MSC cells for this superframe
            std::vector<std::complex<float>> sfCells;
            sfCells.reserve(static_cast<size_t>(kFramesPerSf * nMux + nLoss));
            for (int f = 0; f < kFramesPerSf; ++f) {
                const auto& mVec = txMscFrames[static_cast<size_t>(sf * kFramesPerSf + f)];
                sfCells.insert(sfCells.end(), mVec.begin(), mVec.end());
            }
            for (int d = 0; d < nLoss; ++d) sfCells.push_back(kDummyCell);
            size_t sfMscCursor = 0;

            for (int f = 0; f < kFramesPerSf; ++f) {
                auto cmap = Drm::buildFrameCellMap(kMode, kSpecOcc, f);

                Drm::FacData fac;
                fac.identity = f; // 0, 1, 2
                fac.rmFlag = false;
                fac.specOcc = kSpecOcc;
                fac.shortInterleaver = true;
                fac.mscMode = kMscMode;
                fac.sdcMode = kSdcMode;
                fac.numAudioServices = 1;
                fac.numDataServices = 0;
                fac.numServicesInFac = 1;
                fac.service[0].valid = true;
                fac.service[0].serviceId = 0x3D1234;
                fac.service[0].shortId = 0;
                fac.service[0].language = 5;    // English
                fac.service[0].isData = false;
                fac.service[0].descriptor = 10; // Pop Music
                auto facBits = Drm::buildFacBits(kMode, fac);
                auto facCells = Drm::encodeFacCells(kMode, facBits);

                // Populate 2D time-frequency grid for all 15 symbols
                std::vector<std::vector<std::complex<float>>> grid(
                    static_cast<size_t>(cmap.ns),
                    std::vector<std::complex<float>>(kN, {0.0f, 0.0f}));

                for (int s = 0; s < cmap.ns; ++s) {
                    for (int k = cmap.kMin; k <= cmap.kMax; ++k) {
                        const auto& ci = cmap.at(s, k);
                        if (ci.type == Drm::CellType::GainPilot ||
                            ci.type == Drm::CellType::FreqPilot ||
                            ci.type == Drm::CellType::TimePilot ||
                            ci.type == Drm::CellType::AfsPilot) {
                            size_t bin = (k >= 0) ? static_cast<size_t>(k) : static_cast<size_t>(kN + k);
                            grid[static_cast<size_t>(s)][bin] = ci.pilotVal;
                        }
                    }
                }
                for (size_t i = 0; i < cmap.facCells.size() && i < facCells.size(); ++i) {
                    int s = cmap.facCells[i].s;
                    int k = cmap.facCells[i].k;
                    size_t bin = (k >= 0) ? static_cast<size_t>(k) : static_cast<size_t>(kN + k);
                    grid[static_cast<size_t>(s)][bin] = facCells[i];
                }
                if (f == 0) {
                    for (size_t i = 0; i < cmap.sdcCells.size() && i < sdcCells.size(); ++i) {
                        int s = cmap.sdcCells[i].s;
                        int k = cmap.sdcCells[i].k;
                        size_t bin = (k >= 0) ? static_cast<size_t>(k) : static_cast<size_t>(kN + k);
                        grid[static_cast<size_t>(s)][bin] = sdcCells[i];
                    }
                }
                for (const auto& mc : cmap.mscCells) {
                    size_t bin = (mc.k >= 0) ? static_cast<size_t>(mc.k) : static_cast<size_t>(kN + mc.k);
                    std::complex<float> val = (sfMscCursor < sfCells.size()) ? sfCells[sfMscCursor++] : kDummyCell;
                    grid[static_cast<size_t>(mc.s)][bin] = val;
                }

                // IFFT + Cyclic Prefix per symbol
                for (int s = 0; s < cmap.ns; ++s) {
                    auto& fBins = grid[static_cast<size_t>(s)];
                    ifft.transform(fBins, true);
                    for (int i = kN - kG; i < kN; ++i) drm30Frame48k_.push_back(fBins[static_cast<size_t>(i)] * timeScale);
                    for (int i = 0; i < kN; ++i)       drm30Frame48k_.push_back(fBins[static_cast<size_t>(i)] * timeScale);
                }
            }
        }
    }

    // ========================================================================
    // 2. DRM+ Mode E (specOcc=0, 96 kHz BW, Tu=432, Tg=48 @ 192 kHz)
    //    3 Superframes = 12 Logical Frames = 480 Symbols = 1.2 seconds
    //    lcm(M_TF=4, D=6, 2) = 12 => mathematically seamless loop across D=6 interleaver!
    //    4-QAM SM EEP (protB=3 R=1/2 -> 931 bytes/frame = 74.5 kbps)
    // ========================================================================
    {
        constexpr Drm::Mode kMode = Drm::Mode::E;
        constexpr int kSpecOcc = 0;
        constexpr int kMscMode = 3; // 4-QAM SM
        constexpr int kSdcMode = 0; // 4-QAM R=1/2
        constexpr int kProtB   = 3; // R=1/2
        constexpr int kNumSuperframes = 3;
        constexpr int kFramesPerSf = 4;
        constexpr int kTotalFrames = kNumSuperframes * kFramesPerSf; // 12 logical frames = 1.2 s
        constexpr int kN = 432;
        constexpr int kG = 48;

        int nMux = 0, nLoss = 0;
        Drm::getMscCellCounts(kMode, kSpecOcc, nMux, nLoss);
        auto mscParams = Drm::computeMscParams(kMode, kSpecOcc, kMscMode, 0, kProtB, 0);
        const int frameBytes = mscParams.lMux / 8;         // 931 bytes
        const int halfAudioBytes = frameBytes - 4;         // 927 bytes per logical frame
        const int audioSfBytes = halfAudioBytes * 2;       // 1854 bytes per 200 ms audio superframe

        // Build SDC (identical for every Frame 0)
        Drm::SdcData sdc;
        sdc.afsIndex = 1;
        sdc.hasMuxDesc = true;
        sdc.protLevelA = 0;
        sdc.protLevelB = kProtB;
        sdc.numStreams = 1;
        sdc.streams[0].bytesPartA = 0;
        sdc.streams[0].bytesPartB = frameBytes;
        sdc.services[0].hasLabel = true;
        sdc.services[0].label = "DRM+ VHF HD";
        sdc.services[0].isoLanguage = "eng";
        sdc.services[0].isoCountry = "gb";
        sdc.hasTime = true;
        sdc.year = 2026; sdc.month = 11; sdc.day = 28; sdc.hour = 12; sdc.minute = 0;
        sdc.audio[0].valid = true;
        sdc.audio[0].shortId = 0;
        sdc.audio[0].streamId = 0;
        sdc.audio[0].audioCoding = 0;     // AAC
        sdc.audio[0].sbrFlag = false;
        sdc.audio[0].audioMode = 0;       // Mono
        sdc.audio[0].samplingRateIdx = 3; // 24 kHz
        sdc.audio[0].sampleRateHz = 24000;
        sdc.audio[0].textFlag = true;
        sdc.audio[0].enhancementFlag = false;
        sdc.audio[0].coderField = 0x1F;   // Internal AAC-LC 960 test profile
        auto sdcBits = Drm::buildSdcBits(kMode, kSpecOcc, kSdcMode, sdc);
        auto sdcCells = Drm::encodeSdcCells(kMode, kSpecOcc, kSdcMode, sdcBits);

        // Encode 6 x 5-frame melodic audio superframes (each = 5 x 1024 = 5120 samples @ 24 kHz)
        const int kNumAudioSfs = kTotalFrames / 2; // 6 audio superframes
        auto melody = synthMelody24k(static_cast<size_t>(kNumAudioSfs * 5120), 523.25); // C5 chord
        Drm::DrmTestAudioEncoder aacEnc;
        aacEnc.init(24000, 40000, audioSfBytes);

        // Build Clause 6.5 Text Message stream (repeat twice across 12 logical frames = 48 bytes)
        auto txtOne = Drm::encodeTextMessageStream("DRM+ VHF FDK-AAC", false); // 24 bytes = 6 chunks
        std::vector<uint8_t> txtStream;
        txtStream.insert(txtStream.end(), txtOne.begin(), txtOne.end());
        txtStream.insert(txtStream.end(), txtOne.begin(), txtOne.end());
        while (txtStream.size() < static_cast<size_t>(kTotalFrames * 4)) {
            txtStream.push_back(0xFF);
        }

        // Encode all 12 un-interleaved logical frames
        std::vector<std::vector<std::complex<float>>> rawMscFrames(kTotalFrames);
        for (int aSf = 0; aSf < kNumAudioSfs; ++aSf) {
            std::vector<uint8_t> audioSf;
            aacEnc.encodeSuperFrame(melody.data() + static_cast<size_t>(aSf * 5120), 5120, 5, audioSfBytes, audioSf);
            audioSf.resize(static_cast<size_t>(audioSfBytes), 0);

            for (int half = 0; half < 2; ++half) {
                int lf = aSf * 2 + half;
                std::vector<uint8_t> lfBytes(
                    audioSf.begin() + static_cast<ptrdiff_t>(half * halfAudioBytes),
                    audioSf.begin() + static_cast<ptrdiff_t>((half + 1) * halfAudioBytes));
                for (int b = 0; b < 4; ++b) {
                    lfBytes.push_back(txtStream[static_cast<size_t>(lf * 4 + b)]);
                }
                auto mscBits = bytesToBitsMsb(lfBytes, mscParams.lMux);
                rawMscFrames[static_cast<size_t>(lf)] = Drm::encodeMscCells(mscParams, mscBits);
            }
        }

        // Prime Mode E D=6 cell interleaver with pass 1 (frames 0..11), record pass 2 (frames 0..11)
        Drm::MscCellInterleaver cellInterl;
        cellInterl.configure(nMux, true, 6);
        for (int f = 0; f < kTotalFrames; ++f) {
            (void)cellInterl.process(rawMscFrames[static_cast<size_t>(f)]);
        }
        std::vector<std::vector<std::complex<float>>> txMscFrames(kTotalFrames);
        for (int f = 0; f < kTotalFrames; ++f) {
            txMscFrames[static_cast<size_t>(f)] = cellInterl.process(rawMscFrames[static_cast<size_t>(f)]);
        }

        // Precompute 432-point complex exponential table exp(+j 2pi m / 432) for fast IDFT
        std::vector<std::complex<float>> expTable(kN);
        for (int m = 0; m < kN; ++m) {
            double ang = 2.0 * kGenPi * static_cast<double>(m) / static_cast<double>(kN);
            expTable[static_cast<size_t>(m)] = { static_cast<float>(std::cos(ang)), static_cast<float>(std::sin(ang)) };
        }

        drmPlusFrame192k_.clear();
        drmPlusFrame192k_.reserve(static_cast<size_t>(kTotalFrames * 40 * (kN + kG)));

        const std::complex<float> kDummyCell(0.70710678f, 0.70710678f);
        // RMS of sum_{k=-106..106} X[k] exp(+j 2pi k n / 432) is sqrt(~250) ~= 15.8;
        // scale by 0.0155 -> RMS ~ 0.245!
        const float timeScale = 0.0155f;

        for (int sf = 0; sf < kNumSuperframes; ++sf) {
            std::vector<std::complex<float>> sfCells;
            sfCells.reserve(static_cast<size_t>(kFramesPerSf * nMux + nLoss));
            for (int f = 0; f < kFramesPerSf; ++f) {
                const auto& mVec = txMscFrames[static_cast<size_t>(sf * kFramesPerSf + f)];
                sfCells.insert(sfCells.end(), mVec.begin(), mVec.end());
            }
            for (int d = 0; d < nLoss; ++d) sfCells.push_back(kDummyCell);
            size_t sfMscCursor = 0;

            for (int f = 0; f < kFramesPerSf; ++f) {
                auto cmap = Drm::buildFrameCellMap(kMode, kSpecOcc, f);

                Drm::FacData fac;
                fac.rmFlag = true;
                fac.specOcc = kSpecOcc;
                fac.mscMode = kMscMode;
                fac.sdcMode = kSdcMode;
                fac.numAudioServices = 1;
                fac.numDataServices = 0;
                fac.numServicesInFac = 2;
                // Mode E frame indexing: 0:(id=0,tog=0), 1:(id=1,tog=1), 2:(id=1,tog=0), 3:(id=2,tog=1)
                if (f == 0)      { fac.identity = 0; fac.toggleFlag = false; }
                else if (f == 1) { fac.identity = 1; fac.toggleFlag = true;  }
                else if (f == 2) { fac.identity = 1; fac.toggleFlag = false; }
                else             { fac.identity = 2; fac.toggleFlag = true;  }

                for (int sv = 0; sv < 2; ++sv) {
                    fac.service[sv].valid = true;
                    fac.service[sv].serviceId = 0x3E5678;
                    fac.service[sv].shortId = 0;
                    fac.service[sv].language = 5;    // English
                    fac.service[sv].isData = false;
                    fac.service[sv].descriptor = 10; // Pop Music
                }
                auto facBits = Drm::buildFacBits(kMode, fac);
                auto facCells = Drm::encodeFacCells(kMode, facBits);

                std::vector<std::vector<std::complex<float>>> grid(
                    static_cast<size_t>(cmap.ns),
                    std::vector<std::complex<float>>(213, {0.0f, 0.0f})); // index = k + 106

                for (int s = 0; s < cmap.ns; ++s) {
                    for (int k = cmap.kMin; k <= cmap.kMax; ++k) {
                        const auto& ci = cmap.at(s, k);
                        if (ci.type == Drm::CellType::GainPilot ||
                            ci.type == Drm::CellType::FreqPilot ||
                            ci.type == Drm::CellType::TimePilot ||
                            ci.type == Drm::CellType::AfsPilot) {
                            grid[static_cast<size_t>(s)][static_cast<size_t>(k + 106)] = ci.pilotVal;
                        }
                    }
                }
                for (size_t i = 0; i < cmap.facCells.size() && i < facCells.size(); ++i) {
                    grid[static_cast<size_t>(cmap.facCells[i].s)][static_cast<size_t>(cmap.facCells[i].k + 106)] = facCells[i];
                }
                if (f == 0) {
                    for (size_t i = 0; i < cmap.sdcCells.size() && i < sdcCells.size(); ++i) {
                        grid[static_cast<size_t>(cmap.sdcCells[i].s)][static_cast<size_t>(cmap.sdcCells[i].k + 106)] = sdcCells[i];
                    }
                }
                for (const auto& mc : cmap.mscCells) {
                    std::complex<float> val = (sfMscCursor < sfCells.size()) ? sfCells[sfMscCursor++] : kDummyCell;
                    grid[static_cast<size_t>(mc.s)][static_cast<size_t>(mc.k + 106)] = val;
                }

                // Fast table-driven 432-pt IDFT + 48-sample CP
                std::vector<std::complex<float>> timeSym(kN);
                for (int s = 0; s < cmap.ns; ++s) {
                    const auto& car = grid[static_cast<size_t>(s)];
                    for (int n = 0; n < kN; ++n) {
                        float accR = 0.0f, accI = 0.0f;
                        int phaseIdx = ((kN - (106 * n) % kN) % kN);
                        for (int idx = 0; idx < 213; ++idx) {
                            const auto& c = car[static_cast<size_t>(idx)];
                            const auto& w = expTable[static_cast<size_t>(phaseIdx)];
                            accR += c.real() * w.real() - c.imag() * w.imag();
                            accI += c.real() * w.imag() + c.imag() * w.real();
                            phaseIdx += n;
                            if (phaseIdx >= kN) phaseIdx -= kN;
                        }
                        timeSym[static_cast<size_t>(n)] = { accR * timeScale, accI * timeScale };
                    }
                    for (int i = kN - kG; i < kN; ++i) drmPlusFrame192k_.push_back(timeSym[static_cast<size_t>(i)]);
                    for (int i = 0; i < kN; ++i)       drmPlusFrame192k_.push_back(timeSym[static_cast<size_t>(i)]);
                }
            }
        }
    }
}

void TestSignalGenerator::initPM5544Testcard() {
    pm5544Width_ = 768;
    pm5544Height_ = 576;
    pm5544Image_.assign(pm5544Width_ * pm5544Height_, 128);

    int cx = pm5544Width_ / 2;
    int cy = pm5544Height_ / 2;
    int radius = 240;

    for (int y = 0; y < pm5544Height_; ++y) {
        for (int x = 0; x < pm5544Width_; ++x) {
            if ((x % 48 == 0 || x % 48 == 1) || (y % 48 == 0 || y % 48 == 1)) {
                pm5544Image_[y * pm5544Width_ + x] = 230;
            }
        }
    }

    for (int y = 0; y < pm5544Height_; ++y) {
        for (int x = 0; x < pm5544Width_; ++x) {
            bool isBorder = (x < 16 || x >= pm5544Width_ - 16 || y < 16 || y >= pm5544Height_ - 16);
            if (isBorder) {
                int block = (x / 24) + (y / 24);
                pm5544Image_[y * pm5544Width_ + x] = (block % 2 == 0) ? 235 : 16;
            }
        }
    }

    for (int y = 0; y < pm5544Height_; ++y) {
        int dy = y - cy;
        for (int x = 0; x < pm5544Width_; ++x) {
            int dx = x - cx;
            int distSq = dx * dx + dy * dy;

            if (distSq >= (radius - 3) * (radius - 3) && distSq <= radius * radius) {
                pm5544Image_[y * pm5544Width_ + x] = 235;
                continue;
            }

            if (distSq < (radius - 3) * (radius - 3)) {
                uint8_t pixel = 128;

                if (dy < -160) {
                    int bx = (x - cx + 240) / 24;
                    int by = (dy + 240) / 20;
                    pixel = ((bx + by) % 2 == 0) ? 235 : 16;
                } else if (dy < -40) {
                    int barW = 48;
                    int barIdx = (x - (cx - 192)) / barW;
                    if (barIdx >= 0 && barIdx < 8) {
                        const uint8_t palLuma[8] = { 235, 210, 170, 145, 106, 81, 41, 16 };
                        pixel = palLuma[barIdx];
                    }
                } else if (dy < 24) {
                    if (std::abs(dx) < 140 && dy > -32 && dy < 16) {
                        pixel = 16;
                        if (std::abs(dx) > 136 || dy < -29 || dy > 13) {
                            pixel = 235;
                        }
                    }
                } else if (dy < 110) {
                    int blockW = 60;
                    int blockIdx = (x - (cx - 150)) / blockW;
                    if (blockIdx >= 0 && blockIdx < 5) {
                        const int periods[5] = { 16, 10, 6, 4, 2 };
                        int p = periods[blockIdx];
                        pixel = ((x / (p / 2)) % 2 == 0) ? 235 : 16;
                    }
                } else if (dy < 175) {
                    int stepW = 50;
                    int stepIdx = (x - (cx - 150)) / stepW;
                    if (stepIdx >= 0 && stepIdx < 6) {
                        const uint8_t steps[6] = { 16, 60, 104, 148, 192, 235 };
                        pixel = steps[stepIdx];
                    }
                } else {
                    int bx = (x - cx + 240) / 24;
                    int by = (dy + 240) / 20;
                    pixel = ((bx + by) % 2 == 0) ? 235 : 16;
                }

                pm5544Image_[y * pm5544Width_ + x] = pixel;
            }
        }
    }

    auto drawChar5x7 = [this](char c, int px, int py, int scale, uint8_t color) {
        static const uint8_t FONT_R[7] = { 0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11 };
        static const uint8_t FONT_T[7] = { 0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04 };
        static const uint8_t FONT_L[7] = { 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F };
        static const uint8_t FONT_MINUS[7] = { 0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00 };
        static const uint8_t FONT_S[7] = { 0x0E, 0x11, 0x10, 0x0E, 0x01, 0x11, 0x0E };
        static const uint8_t FONT_D[7] = { 0x1C, 0x12, 0x11, 0x11, 0x11, 0x12, 0x1C };
        static const uint8_t FONT_V[7] = { 0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04 };

        const uint8_t* glyph = nullptr;
        if (c == 'R') glyph = FONT_R;
        else if (c == 'T') glyph = FONT_T;
        else if (c == 'L') glyph = FONT_L;
        else if (c == '-') glyph = FONT_MINUS;
        else if (c == 'S') glyph = FONT_S;
        else if (c == 'D') glyph = FONT_D;
        else if (c == 'V') glyph = FONT_V;
        if (!glyph) return;

        for (int row = 0; row < 7; ++row) {
            uint8_t bits = glyph[row];
            for (int col = 0; col < 5; ++col) {
                if (bits & (0x10 >> col)) {
                    for (int sy = 0; sy < scale; ++sy) {
                        for (int sx = 0; sx < scale; ++sx) {
                            int gx = px + col * scale + sx;
                            int gy = py + row * scale + sy;
                            if (gx >= 0 && gx < pm5544Width_ && gy >= 0 && gy < pm5544Height_) {
                                pm5544Image_[gy * pm5544Width_ + gx] = color;
                            }
                        }
                    }
                }
            }
        }
    };

    const char* label = "RTL-SDR TV";
    int scale = 3;
    int charStep = 6 * scale;
    int totalTextW = 10 * charStep;
    int textX = cx - totalTextW / 2 + 6;
    int textY = cy - 18;
    for (int i = 0; label[i] != '\0'; ++i) {
        drawChar5x7(label[i], textX + i * charStep, textY, scale, 235);
    }
}

void TestSignalGenerator::generatorThreadLoop() {
    constexpr size_t BLOCK_SAMPLES = 16384;
    std::vector<uint8_t> iqBuffer(BLOCK_SAMPLES * 2);

    const double lineRate = 15625.0;
    auto nextTick = std::chrono::steady_clock::now();

    while (!shouldStop_) {
        double sRate = 2400000.0;
        double centerHz = 175250000.0;
        {
            std::lock_guard<std::mutex> lock(configMutex_);
            sRate = static_cast<double>(config_.sampleRateHz);
            centerHz = static_cast<double>(config_.frequencyHz);
        }

        const float curNoiseLvl = noiseLevel_.load();

        // --- 1. Check Synthetic DAB+ Mode I Ensembles (5A: 174.928M, 11C: 220.352M, 12B: 225.648M) ---
        static const double kDabMuxFreqs[] = { 174.928e6, 220.352e6, 225.648e6 };
        double matchedDabOffset = 0.0;
        bool isDabHit = false;
        for (double f : kDabMuxFreqs) {
            if (std::abs(centerHz - f) <= 150000.0) {
                matchedDabOffset = f - centerHz;
                isDabHit = true;
                break;
            }
        }

        if (isDabHit && !dabFrame2048_.empty()) {
            const double stepSrc = 2048000.0 / sRate;
            const size_t frameLen = dabFrame2048_.size();
            for (size_t i = 0; i < BLOCK_SAMPLES; ++i) {
                size_t idx0 = static_cast<size_t>(dabPlayPos_) % frameLen;
                size_t idx1 = (idx0 + 1) % frameLen;
                float frac = static_cast<float>(dabPlayPos_ - std::floor(dabPlayPos_));
                std::complex<float> s = dabFrame2048_[idx0] * (1.0f - frac) + dabFrame2048_[idx1] * frac;

                if (std::abs(matchedDabOffset) > 1.0) {
                    double t = static_cast<double>(sampleIndex_) / sRate;
                    double ph = 2.0 * kGenPi * matchedDabOffset * t;
                    s *= std::complex<float>(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph)));
                }

                float nI = ((static_cast<float>(std::rand() % 2000) / 1000.0f) - 1.0f) * curNoiseLvl;
                float nQ = ((static_cast<float>(std::rand() % 2000) / 1000.0f) - 1.0f) * curNoiseLvl;

                int sampleI = std::max(0, std::min(255, static_cast<int>(127.5f + (s.real() + nI) * 110.0f)));
                int sampleQ = std::max(0, std::min(255, static_cast<int>(127.5f + (s.imag() + nQ) * 110.0f)));
                iqBuffer[i * 2 + 0] = static_cast<uint8_t>(sampleI);
                iqBuffer[i * 2 + 1] = static_cast<uint8_t>(sampleQ);

                dabPlayPos_ += stepSrc;
                if (dabPlayPos_ >= static_cast<double>(frameLen)) dabPlayPos_ -= static_cast<double>(frameLen);
                sampleIndex_++;
            }

            if (callback_) callback_(iqBuffer.data(), iqBuffer.size());
            {
                std::lock_guard<std::mutex> lock(statsMutex_);
                stats_.bytesReceived += iqBuffer.size();
                stats_.currentKBytesPerSec = static_cast<float>(sRate * 2.0) / 1024.0f;
            }
            nextTick += std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(static_cast<double>(BLOCK_SAMPLES) / sRate));
            std::this_thread::sleep_until(nextTick);
            continue;
        }

        // --- 2. Check Synthetic DRM30 (HF: 6095, 9500, 9580, 15220, 17575 kHz) & DRM+ (VHF: 87.60, 107.90 MHz) ---
        static const double kDrm30Freqs[] = { 6.095e6, 9.500e6, 9.580e6, 15.220e6, 17.575e6 };
        static const double kDrmPlusFreqs[] = { 87.600e6, 107.900e6 };

        bool isDrm30Hit = false;
        bool isDrmPlusHit = false;
        double drmOffset = 0.0;

        for (double f : kDrm30Freqs) {
            if (std::abs(centerHz - f) <= 15000.0) {
                drmOffset = f - centerHz;
                isDrm30Hit = true;
                break;
            }
        }
        if (!isDrm30Hit) {
            for (double f : kDrmPlusFreqs) {
                if (std::abs(centerHz - f) <= 50000.0) {
                    drmOffset = f - centerHz;
                    isDrmPlusHit = true;
                    break;
                }
            }
        }

        if ((isDrm30Hit && !drm30Frame48k_.empty()) || (isDrmPlusHit && !drmPlusFrame192k_.empty())) {
            const auto& frame = isDrm30Hit ? drm30Frame48k_ : drmPlusFrame192k_;
            const double srcRate = isDrm30Hit ? 48000.0 : 192000.0;
            const double stepSrc = srcRate / sRate;
            const size_t frameLen = frame.size();

            for (size_t i = 0; i < BLOCK_SAMPLES; ++i) {
                size_t idx0 = static_cast<size_t>(drmPlayPos_) % frameLen;
                size_t idx1 = (idx0 + 1) % frameLen;
                float frac = static_cast<float>(drmPlayPos_ - std::floor(drmPlayPos_));
                std::complex<float> s = frame[idx0] * (1.0f - frac) + frame[idx1] * frac;

                if (std::abs(drmOffset) > 0.5) {
                    double t = static_cast<double>(sampleIndex_) / sRate;
                    double ph = 2.0 * kGenPi * drmOffset * t;
                    s *= std::complex<float>(static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph)));
                }

                float nI = ((static_cast<float>(std::rand() % 2000) / 1000.0f) - 1.0f) * curNoiseLvl;
                float nQ = ((static_cast<float>(std::rand() % 2000) / 1000.0f) - 1.0f) * curNoiseLvl;

                int sampleI = std::max(0, std::min(255, static_cast<int>(127.5f + (s.real() + nI) * 110.0f)));
                int sampleQ = std::max(0, std::min(255, static_cast<int>(127.5f + (s.imag() + nQ) * 110.0f)));
                iqBuffer[i * 2 + 0] = static_cast<uint8_t>(sampleI);
                iqBuffer[i * 2 + 1] = static_cast<uint8_t>(sampleQ);

                drmPlayPos_ += stepSrc;
                if (drmPlayPos_ >= static_cast<double>(frameLen)) drmPlayPos_ -= static_cast<double>(frameLen);
                sampleIndex_++;
            }

            if (callback_) callback_(iqBuffer.data(), iqBuffer.size());
            {
                std::lock_guard<std::mutex> lock(statsMutex_);
                stats_.bytesReceived += iqBuffer.size();
                stats_.currentKBytesPerSec = static_cast<float>(sRate * 2.0) / 1024.0f;
            }
            nextTick += std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(static_cast<double>(BLOCK_SAMPLES) / sRate));
            std::this_thread::sleep_until(nextTick);
            continue;
        }

        // --- 3. Simulated LW/MW/SW/FM/Airband/Ham/ISM analog stations ---
        bool isAmFmBand =
            (centerHz >= 0.14e6  && centerHz <= 1.80e6)  || // LW / MW AM broadcast
            (centerHz >= 5.80e6  && centerHz <= 7.55e6)  || // 49m / 41m SW AM
            (centerHz >= 9.35e6  && centerHz <= 10.00e6) || // 31m SW AM
            (centerHz >= 11.55e6 && centerHz <= 12.20e6) || // 25m SW AM
            (centerHz >= 87.8e6  && centerHz <= 107.7e6) ||
            (centerHz >= 117.5e6 && centerHz <= 137.5e6) ||
            (centerHz >= 143.5e6 && centerHz <= 148.5e6) ||
            (centerHz >= 429.5e6 && centerHz <= 440.5e6);

        if (isAmFmBand) {
            struct SimStation {
                double freqHz;
                int mode; // 0: AM, 1: NFM, 2: WFM
                float toneHz;
                float amp;
            };
            static const SimStation kStations[] = {
                // MW / SW Analog AM test stations (avoiding DRM30 test freqs 6095, 9500, 9580, 15220, 17575 kHz)
                {  0.819e6, 0,  600.0f, 0.55f },
                {  0.999e6, 0, 1000.0f, 0.65f },
                {  1.440e6, 0,  440.0f, 0.50f },
                {  6.000e6, 0,  700.0f, 0.55f },
                {  7.200e6, 0,  800.0f, 0.60f },
                {  9.550e6, 0, 1000.0f, 0.65f },
                {  9.720e6, 0,  520.0f, 0.50f },
                { 11.800e6, 0,  880.0f, 0.60f },
                // VHF/UHF FM / Airband / Ham / ISM
                {  90.50e6, 2,  440.0f, 0.55f },
                {  94.20e6, 2,  587.3f, 0.60f },
                {  98.00e6, 2,  659.2f, 0.70f },
                { 101.50e6, 2,  880.0f, 0.65f },
                { 105.70e6, 2,  523.2f, 0.50f },
                { 121.50e6, 0, 1000.0f, 0.55f },
                { 128.00e6, 0,  800.0f, 0.65f },
                { 133.40e6, 0,  440.0f, 0.50f },
                { 145.50e6, 1,  600.0f, 0.65f },
                { 146.80e6, 1, 1000.0f, 0.55f },
                { 433.92e6, 1, 1200.0f, 0.65f },
                { 438.50e6, 1,  750.0f, 0.55f },
            };

            for (size_t i = 0; i < BLOCK_SAMPLES; ++i) {
                double t = static_cast<double>(sampleIndex_) / sRate;
                float sumI = 0.0f;
                float sumQ = 0.0f;

                for (const auto& st : kStations) {
                    double offset = st.freqHz - centerHz;
                    if (std::abs(offset) > sRate * 0.46) continue;

                    double carrierPhase = 2.0 * kGenPi * offset * t;
                    float modSig = std::sin(2.0f * static_cast<float>(kGenPi) * st.toneHz * static_cast<float>(t));

                    if (st.mode == 0) {
                        float env = st.amp * (1.0f + 0.7f * modSig);
                        sumI += env * static_cast<float>(std::cos(carrierPhase));
                        sumQ += env * static_cast<float>(std::sin(carrierPhase));
                    } else {
                        float devHz = (st.mode == 2) ? 55000.0f : 4000.0f;
                        double fmPhase = -(devHz / st.toneHz) * std::cos(2.0 * kGenPi * st.toneHz * t);
                        double totalPhase = carrierPhase + fmPhase;
                        sumI += st.amp * static_cast<float>(std::cos(totalPhase));
                        sumQ += st.amp * static_cast<float>(std::sin(totalPhase));
                    }
                }

                float nI = ((static_cast<float>(std::rand() % 2000) / 1000.0f) - 1.0f) * curNoiseLvl;
                float nQ = ((static_cast<float>(std::rand() % 2000) / 1000.0f) - 1.0f) * curNoiseLvl;

                int sampleI = std::max(0, std::min(255, static_cast<int>(127.5f + (sumI + nI) * 90.0f)));
                int sampleQ = std::max(0, std::min(255, static_cast<int>(127.5f + (sumQ + nQ) * 90.0f)));

                iqBuffer[i * 2 + 0] = static_cast<uint8_t>(sampleI);
                iqBuffer[i * 2 + 1] = static_cast<uint8_t>(sampleQ);
                sampleIndex_++;
            }

            if (callback_) callback_(iqBuffer.data(), iqBuffer.size());
            {
                std::lock_guard<std::mutex> lock(statsMutex_);
                stats_.bytesReceived += iqBuffer.size();
                stats_.currentKBytesPerSec = static_cast<float>(sRate * 2.0) / 1024.0f;
            }
            nextTick += std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(static_cast<double>(BLOCK_SAMPLES) / sRate));
            std::this_thread::sleep_until(nextTick);
            continue;
        }

        // --- 4. Empty HF / DAB channels (noise floor when scanning non-populated HF or DAB blocks) ---
        bool isEmptyHfOrDab = (centerHz < 30.0e6);
        if (!isEmptyHfOrDab) {
            DabBand dummyBand = DabBand::BandIII;
            if (DabDemod::findChannelByFreq(static_cast<uint32_t>(centerHz), dummyBand) >= 0) {
                isEmptyHfOrDab = true;
            }
        }
        if (isEmptyHfOrDab) {
            float noiseAmp = std::max(0.03f, curNoiseLvl);
            for (size_t i = 0; i < BLOCK_SAMPLES; ++i) {
                float nI = ((static_cast<float>(std::rand() % 2000) / 1000.0f) - 1.0f) * noiseAmp;
                float nQ = ((static_cast<float>(std::rand() % 2000) / 1000.0f) - 1.0f) * noiseAmp;
                iqBuffer[i * 2 + 0] = static_cast<uint8_t>(std::max(0, std::min(255, static_cast<int>(127.5f + nI * 90.0f))));
                iqBuffer[i * 2 + 1] = static_cast<uint8_t>(std::max(0, std::min(255, static_cast<int>(127.5f + nQ * 90.0f))));
                sampleIndex_++;
            }
            if (callback_) callback_(iqBuffer.data(), iqBuffer.size());
            {
                std::lock_guard<std::mutex> lock(statsMutex_);
                stats_.bytesReceived += iqBuffer.size();
                stats_.currentKBytesPerSec = static_cast<float>(sRate * 2.0) / 1024.0f;
            }
            nextTick += std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(static_cast<double>(BLOCK_SAMPLES) / sRate));
            std::this_thread::sleep_until(nextTick);
            continue;
        }

        // --- 5. PAL 625/50 Analog TV RF Testcard Generator ---
        double samplesPerLine = sRate / lineRate;

        for (size_t i = 0; i < BLOCK_SAMPLES; ++i) {
            double sampleTime = static_cast<double>(sampleIndex_) / sRate;
            double linePos = std::fmod(static_cast<double>(sampleIndex_), samplesPerLine) / samplesPerLine;
            double lineInFrameDouble = std::fmod(static_cast<double>(sampleIndex_) / samplesPerLine, 625.0);
            int lineInFrame = static_cast<int>(lineInFrameDouble);

            float envelope = 0.70f;
            bool isField2 = (lineInFrame >= 312);
            bool inVbi = false;
            bool isSerrationLine = false;
            int scanlineY = 0;

            if (!isField2) {
                if (lineInFrame < 23 || lineInFrame >= 311) {
                    inVbi = true;
                    isSerrationLine = (lineInFrame >= 2 && lineInFrame <= 4);
                } else {
                    scanlineY = (lineInFrame - 23) * 2;
                }
            } else {
                if (lineInFrame < 336 || lineInFrame >= 624) {
                    inVbi = true;
                    isSerrationLine = (lineInFrame >= 314 && lineInFrame <= 316);
                } else {
                    scanlineY = (lineInFrame - 336) * 2 + 1;
                }
            }

            if (inVbi) {
                if (isSerrationLine) {
                    if (!isField2) {
                        envelope = (linePos < 0.85) ? 1.0f : 0.70f;
                    } else {
                        double f2Pos = std::fmod(linePos + 0.5, 1.0);
                        envelope = (f2Pos < 0.85) ? 1.0f : 0.70f;
                    }
                } else {
                    envelope = (linePos < 0.0734375) ? 1.0f : 0.70f;
                }
            } else {
                if (linePos < 0.0734375) {
                    envelope = 1.00f;
                } else if (linePos < 0.1875) {
                    float burst = 0.0f;
                    if (linePos > 0.09 && linePos < 0.14) {
                        burst = static_cast<float>(std::sin(2.0 * kGenPi * 4.433619e6 * sampleTime)) * 0.10f;
                    }
                    envelope = 0.70f + burst;
                } else if (linePos < 0.9765625) {
                    double u = (linePos - 0.1875) / (0.9765625 - 0.1875);
                    int y = std::max(0, std::min(575, scanlineY));

                    uint8_t lumaByte = 128;
                    TestPatternType pType = patternType_.load();

                    if (pType == TestPatternType::CUSTOM_IMAGE) {
                        std::lock_guard<std::mutex> lock(customImageMutex_);
                        if (!customImage_.empty() && customWidth_ > 0 && customHeight_ > 0) {
                            int sx = std::max(0, std::min(customWidth_ - 1, static_cast<int>(u * customWidth_)));
                            int sy = std::max(0, std::min(customHeight_ - 1, static_cast<int>(static_cast<float>(y) / 576.0f * customHeight_)));
                            lumaByte = customImage_[sy * customWidth_ + sx];
                        } else {
                            pType = TestPatternType::PM5544_TESTCARD;
                        }
                    }

                    if (pType == TestPatternType::EBU_COLORBARS) {
                        int barIndex = std::min(7, static_cast<int>(u * 8.0));
                        const uint8_t barLuma[8] = { 235, 210, 170, 145, 106, 81, 41, 16 };
                        lumaByte = barLuma[barIndex];
                    } else if (pType == TestPatternType::PM5544_TESTCARD) {
                        if (!pm5544Image_.empty()) {
                            int sx = std::max(0, std::min(pm5544Width_ - 1, static_cast<int>(u * pm5544Width_)));
                            lumaByte = pm5544Image_[y * pm5544Width_ + sx];
                        }
                    }

                    float lumaNorm = static_cast<float>(lumaByte) / 255.0f;
                    envelope = 0.70f - (lumaNorm * 0.60f);
                } else {
                    envelope = 0.70f;
                }
            }

            float soundMod = static_cast<float>(std::sin(2.0 * kGenPi * 1000.0 * sampleTime)) * 30000.0f;
            float soundPhase = 2.0f * static_cast<float>(kGenPi) * (5.5e6f + soundMod) * static_cast<float>(sampleTime);
            float soundCarrier = std::sin(soundPhase) * 0.10f;

            float rfTotal = envelope + soundCarrier;
            float noise = ((static_cast<float>(std::rand() % 2000) / 1000.0f) - 1.0f) * curNoiseLvl;
            rfTotal += noise;

            int sampleI = std::max(0, std::min(255, static_cast<int>(127.5f + (rfTotal * 90.0f))));
            int sampleQ = std::max(0, std::min(255, static_cast<int>(127.5f + (noise * 80.0f))));

            iqBuffer[i * 2 + 0] = static_cast<uint8_t>(sampleI);
            iqBuffer[i * 2 + 1] = static_cast<uint8_t>(sampleQ);
            sampleIndex_++;
        }

        if (callback_) callback_(iqBuffer.data(), iqBuffer.size());
        {
            std::lock_guard<std::mutex> lock(statsMutex_);
            stats_.bytesReceived += iqBuffer.size();
            stats_.currentKBytesPerSec = static_cast<float>(sRate * 2.0) / 1024.0f;
        }

        nextTick += std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(static_cast<double>(BLOCK_SAMPLES) / sRate));
        std::this_thread::sleep_until(nextTick);
    }
}

} // namespace RTLSDR
