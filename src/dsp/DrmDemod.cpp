#include "DrmDemod.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace RTLSDR {

static constexpr double kDrmPi    = 3.14159265358979323846;
static constexpr double kDrmTwoPi = 6.28318530717958647692;

static DrmRobustnessMode drmModeToPublic(Drm::Mode m) {
    switch (m) {
        case Drm::Mode::A: return DrmRobustnessMode::ModeA;
        case Drm::Mode::B: return DrmRobustnessMode::ModeB;
        case Drm::Mode::C: return DrmRobustnessMode::ModeC;
        case Drm::Mode::D: return DrmRobustnessMode::ModeD;
        case Drm::Mode::E: return DrmRobustnessMode::ModeE;
    }
    return DrmRobustnessMode::ModeB;
}

static bool publicModeToDrm(DrmRobustnessMode rm, Drm::Mode& out) {
    switch (rm) {
        case DrmRobustnessMode::ModeA: out = Drm::Mode::A; return true;
        case DrmRobustnessMode::ModeB: out = Drm::Mode::B; return true;
        case DrmRobustnessMode::ModeC: out = Drm::Mode::C; return true;
        case DrmRobustnessMode::ModeD: out = Drm::Mode::D; return true;
        case DrmRobustnessMode::ModeE: out = Drm::Mode::E; return true;
        case DrmRobustnessMode::Auto:
        default: return false;
    }
}

static int bwToDefaultSpecOcc(Drm::Mode m, float bwKhz) {
    if (m == Drm::Mode::E) return 0;
    if (m == Drm::Mode::C || m == Drm::Mode::D) {
        return (bwKhz >= 15.0f) ? 5 : 3;
    }
    if (bwKhz <= 4.7f)  return 0;
    if (bwKhz <= 7.0f)  return 1;
    if (bwKhz <= 9.5f)  return 2;
    if (bwKhz <= 14.0f) return 3;
    if (bwKhz <= 19.0f) return 4;
    return 5;
}

const char* DrmDemod::regionToString(DrmRegion r) {
    switch (r) {
        case DrmRegion::MiddleEast:  return "Middle East / MENA";
        case DrmRegion::Europe:      return "Europe";
        case DrmRegion::AsiaPacific: return "Asia-Pacific";
        case DrmRegion::Americas:    return "Americas";
        case DrmRegion::DrmPlusVhf:  return "DRM+ VHF (All Regions)";
        case DrmRegion::AllRegions:
        default:                     return "All Regions";
    }
}

const std::vector<DrmPreset>& DrmDemod::getPresets() {
    static const std::vector<DrmPreset> kPresets = {
        // === MIDDLE EAST / MENA (DRM30 Shortwave) ===
        { "Radio Romania International",     "31m", "Tiganesti, Romania",  "90 kW",  "Strong regional evening coverage into MENA/Europe",          9500000,  DrmStandard::DRM30, DrmRegion::MiddleEast, 10.0f },
        { "Radio Romania International",     "31m", "Tiganesti, Romania",  "90 kW",  "Strong regional evening coverage into MENA/Europe",          9570000,  DrmStandard::DRM30, DrmRegion::MiddleEast, 10.0f },
        { "Radio Romania International",     "31m", "Tiganesti, Romania",  "90 kW",  "Strong regional evening coverage into MENA/Europe",          9580000,  DrmStandard::DRM30, DrmRegion::MiddleEast, 10.0f },
        { "Radio Romania International",     "19m", "Tiganesti, Romania",  "90 kW",  "Daytime/afternoon high-band propagation",                   15250000,  DrmStandard::DRM30, DrmRegion::MiddleEast, 10.0f },
        { "Radio Romania International",     "13m", "Tiganesti, Romania",  "90 kW",  "Daytime/afternoon high-band propagation",                   21470000,  DrmStandard::DRM30, DrmRegion::MiddleEast, 10.0f },
        { "BBC World Service",               "16m", "Woofferton, UK",     "100 kW",  "Daytime English service (check beam azimuths & UTC)",       17575000,  DrmStandard::DRM30, DrmRegion::MiddleEast, 10.0f },
        { "TDF / Radio France Intl (RFI)",   "31m", "Issoudun, France",   "100 kW",  "Scheduled and test transmissions into MENA/Africa",          9565000,  DrmStandard::DRM30, DrmRegion::MiddleEast, 10.0f },
        { "TDF / Radio France Intl (RFI)",   "22m", "Issoudun, France",   "100 kW",  "Scheduled and test transmissions into MENA/Africa",         13740000,  DrmStandard::DRM30, DrmRegion::MiddleEast, 10.0f },
        { "Media Broadcast / Music 4 Joy",   "41m", "Nauen, Germany",     "100 kW",  "Multi-language / music beams into Europe & MENA",            7225000,  DrmStandard::DRM30, DrmRegion::MiddleEast, 10.0f },
        { "Media Broadcast / Music 4 Joy",   "31m", "Nauen, Germany",     "100 kW",  "Multi-language / music beams into Europe & MENA",            9810000,  DrmStandard::DRM30, DrmRegion::MiddleEast, 10.0f },
        { "Media Broadcast / Music 4 Joy",   "22m", "Nauen, Germany",     "100 kW",  "Multi-language / music beams into Europe & MENA",           13650000,  DrmStandard::DRM30, DrmRegion::MiddleEast, 10.0f },
        { "Media Broadcast / Music 4 Joy",   "22m", "Nauen, Germany",     "100 kW",  "Multi-language / music beams into Europe & MENA",           13730000,  DrmStandard::DRM30, DrmRegion::MiddleEast, 10.0f },
        { "China National Radio (CNR-1)",    "31m", "Urumqi, China",       "30 kW",  "Western China site with strong spillover into MENA",         9655000,  DrmStandard::DRM30, DrmRegion::MiddleEast, 10.0f },
        { "China National Radio (CNR-1)",    "16m", "Urumqi, China",       "30 kW",  "Western China site with strong spillover into MENA",        17830000,  DrmStandard::DRM30, DrmRegion::MiddleEast, 10.0f },
        { "Radio Kuwait / MENA SW Beam",     "19m", "Sulaibiyah, Kuwait", "100 kW",  "Regional Middle East / Europe SW DRM test channel",         15220000,  DrmStandard::DRM30, DrmRegion::MiddleEast, 10.0f },

        // === EUROPE (DRM30 LW / MW / SW) ===
        { "LW 177 kHz (Europe DRM)",         "LW",  "Zehlendorf, Germany", "50 kW",  "Longwave DRM30 groundwave/skywave reference",                 177000,  DrmStandard::DRM30, DrmRegion::Europe,      9.0f },
        { "MW 999 kHz (Medium Wave)",        "MW",  "Europe MW",           "20 kW",  "Mediumwave 9 kHz DRM30 channel",                              999000,  DrmStandard::DRM30, DrmRegion::Europe,      9.0f },
        { "MW 1440 kHz (Medium Wave)",       "MW",  "Marnach, Lux.",       "50 kW",  "Mediumwave 9 kHz European channel",                          1440000,  DrmStandard::DRM30, DrmRegion::Europe,      9.0f },
        { "HCJB / European 75m DRM",         "75m", "Weenermoor, Germany",  "4 kW",  "Regional night/evening 75m DRM30 broadcast",                 3995000,  DrmStandard::DRM30, DrmRegion::Europe,     10.0f },
        { "49m SW Broadcast (5910 kHz)",     "49m", "Tiganesti, Romania",  "90 kW",  "European evening DRM30 shortwave broadcast",                 5910000,  DrmStandard::DRM30, DrmRegion::Europe,     10.0f },
        { "49m DRM30 Test (6095 kHz)",       "49m", "Europe / Synthetic",  "50 kW",  "European DRM30 & offline synthetic test channel",            6095000,  DrmStandard::DRM30, DrmRegion::Europe,     10.0f },
        { "41m SW Broadcast (7285 kHz)",     "41m", "Europe SW",          "100 kW",  "European 41m evening/night DRM30 channel",                   7285000,  DrmStandard::DRM30, DrmRegion::Europe,     10.0f },
        { "11m Local DRM (26000 kHz)",       "11m", "Local / 26 MHz",       "1 kW",  "20 kHz wide local DRM30 band (xHE-AAC stereo)",             26000000,  DrmStandard::DRM30, DrmRegion::Europe,     20.0f },

        // === ASIA-PACIFIC (DRM30 MW / SW) ===
        { "All India Radio (AIR Bengaluru)", "MW",  "Bengaluru, India",   "200 kW",  "High-power MW DRM30 digital broadcast",                       612000,  DrmStandard::DRM30, DrmRegion::AsiaPacific, 9.0f },
        { "All India Radio (AIR Delhi)",     "MW",  "New Delhi, India",   "200 kW",  "High-power MW DRM30 digital broadcast",                       819000,  DrmStandard::DRM30, DrmRegion::AsiaPacific, 9.0f },
        { "All India Radio (AIR Rajkot)",    "MW",  "Rajkot, India",      "300 kW",  "West India MW DRM30 (nighttime reach into Gulf)",            1071000,  DrmStandard::DRM30, DrmRegion::AsiaPacific, 9.0f },
        { "All India Radio (AIR SW 41m)",    "41m", "Bengaluru, India",   "250 kW",  "Evening SW DRM30 beam to South Asia & Gulf",                 7550000,  DrmStandard::DRM30, DrmRegion::AsiaPacific,10.0f },
        { "All India Radio (AIR SW 31m)",    "31m", "New Delhi, India",   "250 kW",  "Evening/night SW DRM30 beam to Asia & MENA",                 9950000,  DrmStandard::DRM30, DrmRegion::AsiaPacific,10.0f },
        { "All India Radio (AIR SW 19m)",    "19m", "Bengaluru, India",   "250 kW",  "Daytime SW DRM30 beam to South/SE Asia",                    15030000,  DrmStandard::DRM30, DrmRegion::AsiaPacific,10.0f },
        { "China National Radio (CNR-1)",    "31m", "Urumqi, China",       "30 kW",  "Western China DRM30 broadcast",                              9655000,  DrmStandard::DRM30, DrmRegion::AsiaPacific,10.0f },
        { "RNZ Pacific (DRM30)",             "25m", "Rangitaiki, NZ",      "50 kW",  "South Pacific DRM30 digital broadcast",                     11725000,  DrmStandard::DRM30, DrmRegion::AsiaPacific,10.0f },
        { "RNZ Pacific (Daytime DRM30)",     "19m", "Rangitaiki, NZ",      "50 kW",  "Daytime Pacific DRM30 digital broadcast",                   15720000,  DrmStandard::DRM30, DrmRegion::AsiaPacific,10.0f },

        // === AMERICAS (DRM30 SW) ===
        { "WINB Red Lion (DRM30)",           "31m", "Red Lion, PA USA",    "50 kW",  "North America / Caribbean DRM30 SW broadcast",               9265000,  DrmStandard::DRM30, DrmRegion::Americas,   10.0f },
        { "Radio Marti (DRM30 41m)",         "41m", "Greenville, NC USA", "100 kW",  "Evening Americas / Caribbean DRM30 channel",                 7345000,  DrmStandard::DRM30, DrmRegion::Americas,   10.0f },
        { "Radio Marti (DRM30 25m)",         "25m", "Greenville, NC USA", "100 kW",  "Daytime Americas / Caribbean DRM30 channel",                11930000,  DrmStandard::DRM30, DrmRegion::Americas,   10.0f },
        { "RRI Americas Beam (DRM30)",       "31m", "Galbeni, Romania",    "90 kW",  "Trans-Atlantic evening DRM30 beam",                          9740000,  DrmStandard::DRM30, DrmRegion::Americas,   10.0f },
        { "EBC Brasilia (DRM30 Test)",       "25m", "Brasilia, Brazil",    "50 kW",  "South America Amazon/regional DRM30 service",               11910000,  DrmStandard::DRM30, DrmRegion::Americas,   10.0f },

        // === DRM+ VHF (Mode E, 96 kHz BW) ===
        { "DRM+ Band I (66.00 MHz)",         "VHF-I",   "VHF Band I",      "10 kW",  "OIRT / VHF Band I DRM+ Mode E (96 kHz)",                    66000000,  DrmStandard::DRMPlus, DrmRegion::DrmPlusVhf, 96.0f },
        { "DRM+ FM Band II (87.60 MHz)",     "VHF-II",  "Band II / Synth", "10 kW",  "FM Band II edge DRM+ Mode E & synthetic test",              87600000,  DrmStandard::DRMPlus, DrmRegion::DrmPlusVhf, 96.0f },
        { "DRM+ FM Band II (107.90 MHz)",    "VHF-II",  "Band II / Synth", "10 kW",  "FM Band II top DRM+ Mode E & synthetic test",              107900000,  DrmStandard::DRMPlus, DrmRegion::DrmPlusVhf, 96.0f },
        { "DRM+ Band III (174.50 MHz)",      "VHF-III", "VHF Band III",    "10 kW",  "VHF Band III DRM+ Mode E (96 kHz)",                        174500000,  DrmStandard::DRMPlus, DrmRegion::DrmPlusVhf, 96.0f },
    };
    return kPresets;
}

const char* DrmDemod::modeToString(DrmRobustnessMode m) {
    switch (m) {
        case DrmRobustnessMode::ModeA: return "Mode A (Gaussian)";
        case DrmRobustnessMode::ModeB: return "Mode B (Shortwave)";
        case DrmRobustnessMode::ModeC: return "Mode C (Multipath)";
        case DrmRobustnessMode::ModeD: return "Mode D (NVIS)";
        case DrmRobustnessMode::ModeE: return "Mode E (DRM+ VHF)";
        case DrmRobustnessMode::Auto:
        default: return "Auto";
    }
}

DrmDemod::DrmDemod()
    : specFft_(512)
    , fft1024_(1024)
    , avgSpec_(512, -105.0f)
    , lastModeScores_(5, 0.0f)
    , audioRing_(192000, 0.0f)
    , ifWave_(512, 0.0f)
{
    specFft_.setWindow(FftWindow::Hann);
    fft1024_.setWindow(FftWindow::Rectangular);
    bbBuf_.reserve(24576);
    chanFirCoeffs_.assign(kChanFirTaps, 0.0f);
    chanFirDelay_.assign(kChanFirTaps, {0.0f, 0.0f});
    updateChannelFir(0.14f);

    snapshot_.specFreqKhz.resize(512);
    snapshot_.specPowerDbfs.assign(512, -105.0f);
    for (size_t i = 0; i < 512; ++i) {
        snapshot_.specFreqKhz[i] = -24.0f + (static_cast<float>(i) / 511.0f) * 48.0f;
    }
    snapshot_.cpCorrMetric.assign(5, 0.0f);
    snapshot_.ifAudioWave.assign(512, 0.0f);
}

void DrmDemod::setConfig(const DrmConfig& cfg) {
    bool stdChanged  = false;
    bool modeChanged = false;
    bool iqChanged   = false;
    bool svcChanged  = false;
    {
        std::lock_guard<std::mutex> lock(configMutex_);
        stdChanged  = (cfg.standard != config_.standard);
        modeChanged = (cfg.mode != config_.mode);
        iqChanged   = (cfg.invertIq != config_.invertIq);
        svcChanged  = (cfg.selectedServiceIndex != config_.selectedServiceIndex);
        config_ = cfg;
    }
    // Defer DSP buffer mutations to SDR callback thread (prevents race/freeze with GUI thread!)
    if (stdChanged || modeChanged || iqChanged) {
        pendingReset_.store(true, std::memory_order_release);
    } else if (svcChanged) {
        pendingAudioReset_.store(true, std::memory_order_release);
    }
}

DrmConfig DrmDemod::getConfig() const {
    std::lock_guard<std::mutex> lock(configMutex_);
    return config_;
}

void DrmDemod::reset() {
    // Thread-safe: flag DSP thread to clear its own state; immediately reset UI snapshot & audio ring
    pendingReset_.store(true, std::memory_order_release);

    {
        std::lock_guard<std::mutex> alock(audioMutex_);
        audioReadIdx_ = audioWriteIdx_;
        std::fill(ifWave_.begin(), ifWave_.end(), 0.0f);
    }
    {
        std::lock_guard<std::mutex> lock(dataMutex_);
        snapshot_.stats = DrmStats{};
        snapshot_.constI.clear();
        snapshot_.constQ.clear();
        std::fill(snapshot_.cpCorrMetric.begin(), snapshot_.cpCorrMetric.end(), 0.0f);
    }
}

void DrmDemod::performDspReset() {
    bbBuf_.clear();
    specPreFirBuf_.clear();
    symFifo_.clear();
    lastShoulderDb_ = 0.0f;
    ncoPhase_ = 0.0;
    afcOffsetHz_ = 0.0;
    cicAccum_ = {0.0f, 0.0f};
    cicCount_ = 0;
    lpf1I_ = lpf1Q_ = lpf2I_ = lpf2Q_ = 0.0f;
    resampPrev_ = {0.0f, 0.0f};
    resampPos_ = 0.0;
    dcMean_ = {0.0f, 0.0f};
    std::fill(chanFirDelay_.begin(), chanFirDelay_.end(), std::complex<float>(0.0f, 0.0f));
    chanFirIdx_ = 0;
    audioDecimAccum_ = 0.0;
    amDcPrevIn_ = amDcPrevOut_ = 0.0f;
    std::fill(avgSpec_.begin(), avgSpec_.end(), -105.0f);
    std::fill(lastModeScores_.begin(), lastModeScores_.end(), 0.0f);

    modeLocked_ = false;
    frameSyncLocked_ = false;
    intBinOffset_ = 0;
    fineTimingPhase_ = 0.0;
    lastCpCorr_ = 0.0f;
    symbolsSinceFrameStart_ = 0;
    badFacStreak_ = 0;

    hasFac_ = false;
    hasSdc_ = false;
    lastFac_ = Drm::FacData{};
    lastSdc_ = Drm::SdcData{};
    for (int i = 0; i < 4; ++i) facServices_[i] = Drm::FacServiceInfo{};

    collectingSuperFrame_ = false;
    expectedSuperFrameIdx_ = 0;
    sfMscCells_.clear();
    sfMscCsi_.clear();
    mscDeinterleaver_.reset();
    textDecoder_.reset();
    audioDecoder_.reset();

    framesSynced_ = 0;
    facOkCount_ = 0;
    facFailCount_ = 0;
    sdcOkCount_ = 0;
    mscDecodedCount_ = 0;
    lastSnrDb_ = 0.0f;
    lastConstI_.clear();
    lastConstQ_.clear();
}

void DrmDemod::pushAudioSample(float pcm) {
    pcm = std::max(-1.0f, std::min(1.0f, pcm));
    std::lock_guard<std::mutex> lock(audioMutex_);
    audioRing_[audioWriteIdx_] = pcm;
    audioWriteIdx_ = (audioWriteIdx_ + 1) % audioRing_.size();
    if (audioWriteIdx_ == audioReadIdx_) {
        audioReadIdx_ = (audioReadIdx_ + 1) % audioRing_.size();
    }
    ifWave_[ifWaveIdx_] = pcm;
    ifWaveIdx_ = (ifWaveIdx_ + 1) % ifWave_.size();
}

void DrmDemod::pushAudioBlock(const std::vector<float>& pcm48k, float volume, bool enabled) {
    if (pcm48k.empty()) return;
    std::lock_guard<std::mutex> lock(audioMutex_);
    for (float s : pcm48k) {
        float v = std::max(-1.0f, std::min(1.0f, s * volume));
        ifWave_[ifWaveIdx_] = v;
        ifWaveIdx_ = (ifWaveIdx_ + 1) % ifWave_.size();
        if (enabled) {
            audioRing_[audioWriteIdx_] = v;
            audioWriteIdx_ = (audioWriteIdx_ + 1) % audioRing_.size();
            if (audioWriteIdx_ == audioReadIdx_) {
                audioReadIdx_ = (audioReadIdx_ + 1) % audioRing_.size();
            }
        }
    }
}

void DrmDemod::updateChannelFir(float cutoffNorm) {
    cutoffNorm = std::max(0.05f, std::min(0.45f, cutoffNorm));
    if (std::abs(cutoffNorm - chanFirLastCutoffNorm_) < 0.002f) return;
    chanFirLastCutoffNorm_ = cutoffNorm;

    const int mid = kChanFirTaps / 2;
    double sum = 0.0;
    for (int i = 0; i < kChanFirTaps; ++i) {
        int m = i - mid;
        double sinc = (m == 0)
            ? (2.0 * static_cast<double>(cutoffNorm))
            : (std::sin(kDrmTwoPi * static_cast<double>(cutoffNorm) * static_cast<double>(m))
               / (kDrmPi * static_cast<double>(m)));
        // Blackman window (> 58 dB stopband rejection against adjacent HF AM stations!)
        double u = static_cast<double>(i) / static_cast<double>(kChanFirTaps - 1);
        double w = 0.42 - 0.50 * std::cos(kDrmTwoPi * u) + 0.08 * std::cos(2.0 * kDrmTwoPi * u);
        double h = sinc * w;
        chanFirCoeffs_[static_cast<size_t>(i)] = static_cast<float>(h);
        sum += h;
    }
    if (sum > 1e-9) {
        float invSum = static_cast<float>(1.0 / sum);
        for (float& c : chanFirCoeffs_) c *= invSum;
    }
}

void DrmDemod::processIqBytes(const uint8_t* iqData, size_t length, double centerFreqHz, double sampleRateHz) {
    if (!iqData || length < 4 || sampleRateHz <= 0.0) return;

    if (pendingReset_.exchange(false, std::memory_order_acq_rel)) {
        performDspReset();
    } else if (pendingAudioReset_.exchange(false, std::memory_order_acq_rel)) {
        textDecoder_.reset();
        audioDecoder_.reset();
    }

    DrmConfig cfg;
    {
        std::lock_guard<std::mutex> lock(configMutex_);
        cfg = config_;
    }

    const double bbRate = (cfg.standard == DrmStandard::DRMPlus) ? 192000.0 : 48000.0;
    // Stage 1: Integer CIC block decimation to ~2x nominal bbRate (great anti-alias, zero phase distortion)
    const int cicFactor = std::max(1, static_cast<int>(std::floor(sampleRateHz / (bbRate * 2.0))));
    const double interRate = sampleRateHz / static_cast<double>(cicFactor);
    const double resampStep = interRate / bbRate;

    const double shiftHz = cfg.fineOffsetHz + (cfg.autoAfc ? afcOffsetHz_ : 0.0);
    const double ncoStep = -kDrmTwoPi * shiftHz / sampleRateHz;

    // Stage 2: 2-stage anti-alias LPF at intermediate rate (flat across +/-20 kHz so spectrum & Mesa readout
    // are unbiased; sharp channel selectivity is handled by the 31-tap Blackman FIR after specPreFirBuf_)
    float cutoffHz = (cfg.standard == DrmStandard::DRMPlus)
        ? 68000.0f
        : static_cast<float>(bbRate * 0.44);
    float alphaLp = 1.0f - std::exp(-static_cast<float>(kDrmTwoPi) * cutoffHz / static_cast<float>(interRate));

    const double if12kStep = kDrmTwoPi * 12000.0 / 48000.0;
    const double audioStep = bbRate / 48000.0;
    const float invCic = 1.0f / static_cast<float>(cicFactor);

    // Update 31-tap linear-phase channel FIR for DRM30 (sharp >55 dB adjacent AM rejection on HF!)
    const bool useChanFir = (cfg.standard == DrmStandard::DRM30);
    if (useChanFir) {
        float firCutHz = std::min(21000.0f, cfg.bandwidthKhz * 500.0f + 1600.0f);
        updateChannelFir(firCutHz / static_cast<float>(bbRate));
    }
    const float dcAlpha = (cfg.standard == DrmStandard::DRMPlus) ? 0.001f : 0.0005f;

    const size_t numSamples = length / 2;
    const float qSign = cfg.invertIq ? -1.0f : 1.0f;
    for (size_t i = 0; i < numSamples; ++i) {
        float re = (static_cast<float>(iqData[i * 2 + 0]) - 127.5f) / 128.0f;
        float im = ((static_cast<float>(iqData[i * 2 + 1]) - 127.5f) / 128.0f) * qSign;

        if (std::abs(shiftHz) > 0.05) {
            float c = static_cast<float>(std::cos(ncoPhase_));
            float s = static_cast<float>(std::sin(ncoPhase_));
            float nr = re * c - im * s;
            float ni = re * s + im * c;
            re = nr;
            im = ni;
            ncoPhase_ += ncoStep;
            if (ncoPhase_ > kDrmPi) ncoPhase_ -= kDrmTwoPi;
            if (ncoPhase_ < -kDrmPi) ncoPhase_ += kDrmTwoPi;
        }

        cicAccum_ += std::complex<float>(re, im);
        cicCount_++;
        if (cicCount_ < cicFactor) continue;

        std::complex<float> inter = cicAccum_ * invCic;
        cicAccum_ = {0.0f, 0.0f};
        cicCount_ = 0;

        // 2-stage LPF at intermediate rate
        lpf1I_ += alphaLp * (inter.real() - lpf1I_);
        lpf1Q_ += alphaLp * (inter.imag() - lpf1Q_);
        lpf2I_ += alphaLp * (lpf1I_ - lpf2I_);
        lpf2Q_ += alphaLp * (lpf1Q_ - lpf2Q_);
        std::complex<float> cur(lpf2I_, lpf2Q_);

        // Linear fractional resampler to EXACT nominal 48000 Hz / 192000 Hz
        while (resampPos_ <= 1.0) {
            float frac = static_cast<float>(resampPos_);
            std::complex<float> sBb = resampPrev_ + (cur - resampPrev_) * frac;

            // Remove RTL-SDR hardware DC spike (critical on HF Direct Sampling!)
            dcMean_ += dcAlpha * (sBb - dcMean_);
            sBb -= dcMean_;

            // Feed unfiltered +/-24 kHz (or +/-96 kHz) spectrum buffer BEFORE the narrow channel FIR
            // so the spectrum plot shows the true RF noise floor & rectangular DRM mesa!
            specPreFirBuf_.push_back(sBb);
            if (specPreFirBuf_.size() > 2048) {
                specPreFirBuf_.erase(specPreFirBuf_.begin(), specPreFirBuf_.begin() + 1024);
            }

            // Sharp 31-tap linear-phase channel FIR for DRM30 (blocks adjacent AM shortwave stations!)
            if (useChanFir) {
                chanFirDelay_[static_cast<size_t>(chanFirIdx_)] = sBb;
                float accR = 0.0f, accI = 0.0f;
                int p = chanFirIdx_;
                for (int t = 0; t < kChanFirTaps; ++t) {
                    const float h = chanFirCoeffs_[static_cast<size_t>(t)];
                    const auto& x = chanFirDelay_[static_cast<size_t>(p)];
                    accR += h * x.real();
                    accI += h * x.imag();
                    if (--p < 0) p = kChanFirTaps - 1;
                }
                chanFirIdx_ = (chanFirIdx_ + 1) % kChanFirTaps;
                sBb = { accR, accI };
            }

            bbBuf_.push_back(sBb);

            // Non-native audio modes (12 kHz-IF bridge for external Dream, or AM envelope monitor)
            if (cfg.audioMode != DrmAudioMode::NativeDrmAudio) {
                audioDecimAccum_ += 1.0;
                if (audioDecimAccum_ >= audioStep) {
                    audioDecimAccum_ -= audioStep;
                    float pcm = 0.0f;
                    if (cfg.audioMode == DrmAudioMode::If12kHzForDream) {
                        float c12 = static_cast<float>(std::cos(if12kPhase_));
                        float s12 = static_cast<float>(std::sin(if12kPhase_));
                        if12kPhase_ += if12kStep;
                        if (if12kPhase_ > kDrmTwoPi) if12kPhase_ -= kDrmTwoPi;
                        pcm = (sBb.real() * c12 - sBb.imag() * s12) * 2.5f * cfg.volume;
                    } else {
                        float env = std::abs(sBb);
                        float dcBlk = env - amDcPrevIn_ + 0.995f * amDcPrevOut_;
                        amDcPrevIn_ = env;
                        amDcPrevOut_ = dcBlk;
                        pcm = dcBlk * 2.5f * cfg.volume;
                    }
                    if (cfg.audioEnabled) pushAudioSample(pcm);
                }
            }
            resampPos_ += resampStep;
        }
        resampPos_ -= 1.0;
        resampPrev_ = cur;
    }

    processBasebandBuffer(bbRate, centerFreqHz, cfg);
}

// ============================================================================
// Baseband OFDM Acquisition, Tracking & Full ETSI ES 201 980 Decode Loop
// ============================================================================

void DrmDemod::processBasebandBuffer(double bbRate, double centerFreqHz, const DrmConfig& cfg) {
    // Keep FIFO bounded so USB callback never stalls or grows unbounded
    if (bbBuf_.size() > 36864) {
        bbBuf_.erase(bbBuf_.begin(), bbBuf_.begin() + static_cast<ptrdiff_t>(bbBuf_.size() - 20480));
    }

    // Must exceed (numAvg+1)*Ts_max + Tu_max + 8 = 9*1280 + 1152 + 8 = 12680 for 8-symbol HF Mode A/B!
    const size_t minAnalyze = (cfg.standard == DrmStandard::DRMPlus) ? 2400 : 12800;
    if (bbBuf_.size() < minAnalyze) return;

    // 1. Update zoomed UNFILTERED baseband spectrum (+/-24 kHz DRM30 or +/-96 kHz DRM+) & measure channel shoulder
    std::vector<float> specDb;
    const auto& specSrc = (specPreFirBuf_.size() >= 512) ? specPreFirBuf_ : bbBuf_;
    specFft_.process(specSrc, specDb);
    for (size_t i = 0; i < 512 && i < specDb.size(); ++i) {
        avgSpec_[i] = 0.65f * avgSpec_[i] + 0.35f * specDb[i];
    }

    // Compute in-band vs out-of-band spectral shoulder (dB above surrounding noise floor)
    {
        const float halfSpanKhz = static_cast<float>(bbRate / 2000.0);
        const float inHalfKhz = std::min(halfSpanKhz * 0.55f, cfg.bandwidthKhz * 0.45f);
        const float outLoKhz  = std::min(halfSpanKhz * 0.65f, cfg.bandwidthKhz * 0.5f + 2.0f);
        const float outHiKhz  = std::min(halfSpanKhz * 0.72f, outLoKhz + 6.0f);
        double inSum = 0.0, outSum = 0.0;
        int inCnt = 0, outCnt = 0;
        for (size_t i = 0; i < 512; ++i) {
            float fKhz = std::abs(-halfSpanKhz + (static_cast<float>(i) / 511.0f) * (2.0f * halfSpanKhz));
            if (fKhz > 0.35f && fKhz <= inHalfKhz) {
                inSum += avgSpec_[i];
                inCnt++;
            } else if (fKhz >= outLoKhz && fKhz <= outHiKhz) {
                outSum += avgSpec_[i];
                outCnt++;
            }
        }
        if (inCnt > 0 && outCnt > 0) {
            lastShoulderDb_ = static_cast<float>((inSum / inCnt) - (outSum / outCnt));
        }
    }

    double powSum = 0.0;
    size_t rssiN = std::min<size_t>(1024, bbBuf_.size());
    for (size_t i = 0; i < rssiN; ++i) {
        powSum += static_cast<double>(std::norm(bbBuf_[i]));
    }
    float rssiDbfs = 10.0f * std::log10(std::max(1e-12, powSum / static_cast<double>(rssiN)));

    // 2. Mode & Symbol Timing Acquisition
    if (!modeLocked_) {
        Drm::Mode bestMode = (cfg.standard == DrmStandard::DRMPlus) ? Drm::Mode::E : Drm::Mode::B;
        int bestStart = 0;
        float bestCorr = 0.0f;
        float fracCfo = 0.0f;
        std::vector<float> scores(5, 0.0f);

        bool gotSync = acquireSymbolAndMode(cfg, bbRate, bestMode, bestStart, bestCorr, fracCfo, scores);
        lastCpCorr_ = bestCorr;
        lastModeScores_ = scores;

        if (gotSync && rssiDbfs > -82.0f) {
            lockedMode_ = bestMode;
            lockedSpecOcc_ = bwToDefaultSpecOcc(bestMode, cfg.bandwidthKhz);
            modeLocked_ = true;
            frameSyncLocked_ = false;
            symFifo_.clear();
            intBinOffset_ = 0;
            fineTimingPhase_ = 0.0;
            badFacStreak_ = 0;

            if (cfg.autoAfc && std::abs(fracCfo) > 0.5f) {
                afcOffsetHz_ += static_cast<double>(fracCfo);
            }

            // Advance buffer to exact guard-interval start of the acquired symbol
            if (bestStart > 0 && static_cast<size_t>(bestStart) < bbBuf_.size()) {
                bbBuf_.erase(bbBuf_.begin(), bbBuf_.begin() + bestStart);
            }
        } else {
            // Trim buffer while searching so we don't grow unbounded
            size_t consume = (cfg.standard == DrmStandard::DRMPlus) ? 960 : 1280;
            bbBuf_.erase(bbBuf_.begin(), bbBuf_.begin() + std::min(consume, bbBuf_.size()));
            {
                std::lock_guard<std::mutex> slock(scanMutex_);
                if (scanning_) scanFramesOnChannel_++;
            }
            updateSnapshotMetrics(bbRate, centerFreqHz, rssiDbfs, lastModeScores_, cfg);
            return;
        }
    }

    // 3. Symbol-by-symbol OFDM Demodulation & Frame Alignment
    const auto& mp = Drm::getModeParams(lockedMode_);
    // Choose extraction carrier span wide enough for integer CFO search + current bandwidth.
    // Keep span constant across frameSyncLocked_ transitions (or only update when symFifo_ is empty)
    // so we NEVER wipe aligned mid-frame symbols from symFifo_!
    int kMinNeed = -114, kMaxNeed = 114;
    Drm::getCarrierBounds(lockedMode_, lockedSpecOcc_, kMinNeed, kMaxNeed);
    int searchMargin = (lockedMode_ == Drm::Mode::E) ? 0 : 32;
    int curKMin = kMinNeed - searchMargin;
    int curKMax = kMaxNeed + searchMargin;
    if ((curKMin != symKMin_ || curKMax != symKMax_) && symFifo_.empty()) {
        symKMin_ = curKMin;
        symKMax_ = curKMax;
    }

    const int cpMargin = std::min(16, mp.tg / 4);
    int symsProcessed = 0;
    const int maxSymsPerCall = (lockedMode_ == Drm::Mode::E) ? 48 : 20;

    while (bbBuf_.size() >= static_cast<size_t>(mp.ts + 16) && symsProcessed < maxSymsPerCall) {
        if (pendingReset_.load(std::memory_order_acquire)) break;
        symsProcessed++;
        // Measure live CP correlation at current symbol boundary
        float bestLocalM = 0.0f;
        int searchHi = frameSyncLocked_ ? 4 : 6;
        for (int off = 0; off <= searchHi; ++off) {
            std::complex<float> acc(0.0f, 0.0f);
            float e1 = 0.0f, e2 = 0.0f;
            int step = (mp.tg >= 128) ? 2 : 1;
            for (int n = 0; n < mp.tg; n += step) {
                const auto& a = bbBuf_[static_cast<size_t>(off + n)];
                const auto& b = bbBuf_[static_cast<size_t>(off + n + mp.tu)];
                acc += a * std::conj(b);
                e1 += std::norm(a);
                e2 += std::norm(b);
            }
            float m = std::abs(acc) / std::sqrt(std::max(1e-12f, e1 * e2));
            if (m > bestLocalM) {
                bestLocalM = m;
            }
        }

        lastCpCorr_ = 0.7f * lastCpCorr_ + 0.3f * bestLocalM;
        int scoreIdx = static_cast<int>(lockedMode_);
        if (scoreIdx >= 0 && scoreIdx < 5) lastModeScores_[static_cast<size_t>(scoreIdx)] = lastCpCorr_;

        if (lastCpCorr_ < 0.18f || rssiDbfs < -90.0f) {
            // Lost OFDM carrier lock
            modeLocked_ = false;
            frameSyncLocked_ = false;
            symFifo_.clear();
            hasFac_ = false;
            collectingSuperFrame_ = false;
            break;
        }

        // Extract useful symbol safely inside the cyclic prefix (cpMargin samples early)
        // so there is zero ISI from the next symbol; equalizer unwraps the linear phase slope.
        int symBase = mp.tg - cpMargin;
        std::vector<std::complex<float>> bins;
        extractSymbolSpectrum(bbBuf_.data() + symBase, mp.tu, symKMin_, symKMax_, intBinOffset_, bins);
        symFifo_.push_back(std::move(bins));

        // Consume one full symbol + any integer timing nudge from pilot equalizer
        int advance = mp.ts;
        if (frameSyncLocked_ && std::abs(fineTimingPhase_) >= 1.0) {
            int nudge = (fineTimingPhase_ > 0.0) ? 1 : -1;
            advance += nudge;
            fineTimingPhase_ -= static_cast<double>(nudge);
        }
        advance = std::max(1, std::min(static_cast<int>(bbBuf_.size()), advance));
        bbBuf_.erase(bbBuf_.begin(), bbBuf_.begin() + advance);

        // 4. Frame Sync Acquisition (Integer CFO + Time Reference Pilot Correlation)
        if (!frameSyncLocked_) {
            if (static_cast<int>(symFifo_.size()) >= mp.ns) {
                // Step 4a: Estimate integer carrier offset (Modes A-D)
                if (lockedMode_ != Drm::Mode::E) {
                    int dk = estimateIntegerCfo(lockedMode_, symFifo_, symKMin_, symKMax_);
                    if (dk != 0) {
                        if (cfg.autoAfc) {
                            afcOffsetHz_ += static_cast<double>(dk) * (bbRate / static_cast<double>(mp.tu));
                            // Flush buffered old-frequency samples so we re-acquire cleanly at new AFC!
                            bbBuf_.clear();
                            symFifo_.clear();
                            modeLocked_ = false;
                            break;
                        } else {
                            intBinOffset_ += dk;
                            symFifo_.clear();
                            continue;
                        }
                    }
                }

                // Step 4b: Locate symbol s=0 using Time Reference Pilots
                float trScore = 0.0f;
                int s0 = detectFrameStartSymbol(lockedMode_, symFifo_, symKMin_, symKMax_, trScore);
                if (trScore > 0.25f) {
                    if (s0 > 0) {
                        symFifo_.erase(symFifo_.begin(), symFifo_.begin() + s0);
                    }
                    frameSyncLocked_ = true;
                    badFacStreak_ = 0;
                    // Shrink extraction range on next frame if needed; keep current symFifo_ synced
                } else {
                    // Drop oldest half-frame and retry
                    symFifo_.erase(symFifo_.begin(), symFifo_.begin() + mp.ns / 2);
                }
            }
        }

        // 5. Complete Transmission Frame Processing (Equalizer -> FAC -> SDC -> MSC -> Audio!)
        if (frameSyncLocked_ && static_cast<int>(symFifo_.size()) >= mp.ns) {
            std::vector<std::vector<std::complex<float>>> frame(
                symFifo_.begin(), symFifo_.begin() + mp.ns);
            symFifo_.erase(symFifo_.begin(), symFifo_.begin() + mp.ns);

            processTransmissionFrame(lockedMode_, lockedSpecOcc_, frame, symKMin_, symKMax_, centerFreqHz, cfg);
            framesSynced_++;

            {
                std::lock_guard<std::mutex> slock(scanMutex_);
                if (scanning_) scanFramesOnChannel_++;
            }
        }
    }

    updateSnapshotMetrics(bbRate, centerFreqHz, rssiDbfs, lastModeScores_, cfg);
}

bool DrmDemod::acquireSymbolAndMode(const DrmConfig& cfg, double bbRate,
                                    Drm::Mode& outMode, int& outSymStart,
                                    float& outCorr, float& outFracCfo,
                                    std::vector<float>& outModeScores)
{
    outModeScores.assign(5, 0.0f);
    std::vector<Drm::Mode> candidates;
    Drm::Mode forced = Drm::Mode::B;
    if (cfg.standard == DrmStandard::DRMPlus) {
        candidates.push_back(Drm::Mode::E);
    } else if (publicModeToDrm(cfg.mode, forced) && forced != Drm::Mode::E) {
        candidates.push_back(forced);
    } else {
        candidates = { Drm::Mode::A, Drm::Mode::B, Drm::Mode::C, Drm::Mode::D };
    }

    float bestContrast = 0.0f;
    float bestRawPeak = 0.0f;
    int bestPos = 0;
    std::complex<float> bestC(0.0f, 0.0f);
    Drm::Mode bestMode = candidates[0];

    for (Drm::Mode m : candidates) {
        const auto& mp = Drm::getModeParams(m);
        // Average CP correlation across 8 consecutive symbols on HF DRM30 (2 on DRM+)
        // so band-limited white noise peaks drop below ~0.12 while real fading DRM stays > 0.35!
        const int numAvg = (m == Drm::Mode::E) ? 2 : 8;
        const size_t need = static_cast<size_t>((numAvg + 1) * mp.ts + mp.tu + 8);
        if (bbBuf_.size() < need) continue;

        auto evalMultiCp = [&](int pos, float& mOut) -> std::complex<float> {
            std::complex<float> acc(0.0f, 0.0f);
            float e1 = 0.0f, e2 = 0.0f;
            int step = (mp.tg >= 256) ? 2 : 1;
            for (int sy = 0; sy < numAvg; ++sy) {
                int base = pos + sy * mp.ts;
                for (int n = 0; n < mp.tg; n += step) {
                    const auto& a = bbBuf_[static_cast<size_t>(base + n)];
                    const auto& b = bbBuf_[static_cast<size_t>(base + n + mp.tu)];
                    acc += a * std::conj(b);
                    e1 += std::norm(a);
                    e2 += std::norm(b);
                }
            }
            mOut = std::abs(acc) / std::sqrt(std::max(1e-12f, e1 * e2));
            return acc;
        };

        float modeMax = 0.0f;
        float modeMin = 1.0f;
        int modePos = 0;
        std::complex<float> modeC(0.0f, 0.0f);
        for (int pos = 0; pos < mp.ts; pos += 8) {
            float mVal = 0.0f;
            auto cVal = evalMultiCp(pos, mVal);
            if (mVal > modeMax) { modeMax = mVal; modePos = pos; modeC = cVal; }
            if (mVal < modeMin) { modeMin = mVal; }
        }
        int rLo = std::max(0, modePos - 8);
        int rHi = std::min(mp.ts - 1, modePos + 8);
        for (int pos = rLo; pos <= rHi; ++pos) {
            float mVal = 0.0f;
            auto cVal = evalMultiCp(pos, mVal);
            if (mVal > modeMax) { modeMax = mVal; modePos = pos; modeC = cVal; }
        }

        // Peak-to-valley CP contrast rejects BOTH CW/AM carriers (modeMax ~= modeMin)
        // AND band-limited white noise (8-symbol averaging keeps noise contrast < 0.14)!
        float modeContrast = std::max(0.0f, modeMax - modeMin);
        outModeScores[static_cast<size_t>(m)] = modeContrast;
        if (modeContrast > bestContrast) {
            bestContrast = modeContrast;
            bestRawPeak = modeMax;
            bestPos = modePos;
            bestC = modeC;
            bestMode = m;
        }
    }

    outMode = bestMode;
    outSymStart = bestPos;
    outCorr = bestContrast;
    const auto& mp = Drm::getModeParams(bestMode);
    float angle = -std::arg(bestC);
    outFracCfo = static_cast<float>(angle * bbRate / (kDrmTwoPi * static_cast<double>(mp.tu)));
    return (bestRawPeak >= 0.34f && bestContrast >= 0.26f);
}

void DrmDemod::extractSymbolSpectrum(const std::complex<float>* samples, int tu,
                                     int kMin, int kMax, int intBinShift,
                                     std::vector<std::complex<float>>& outBins)
{
    const int nBins = kMax - kMin + 1;
    outBins.assign(static_cast<size_t>(nBins), {0.0f, 0.0f});
    const float invSqrtN = 1.0f / std::sqrt(static_cast<float>(tu));

    if (tu == 1024) {
        // Fast O(N log N) radix-2 FFT for Mode B
        std::vector<std::complex<float>> buf(samples, samples + 1024);
        fft1024_.transform(buf, false);
        for (int k = kMin; k <= kMax; ++k) {
            int kSrc = k + intBinShift;
            int bin = ((kSrc % 1024) + 1024) % 1024;
            outBins[static_cast<size_t>(k - kMin)] = buf[static_cast<size_t>(bin)] * invSqrtN;
        }
        return;
    }

    // Exact N-point DFT over active carrier span (for Tu = 1152, 704, 448, 432)
    // Uses Goertzel / recurrence phasor: ~200 bins x 432..1152 samples is very fast in -O3
    for (int k = kMin; k <= kMax; ++k) {
        int kSrc = k + intBinShift;
        double wStep = -kDrmTwoPi * static_cast<double>(kSrc) / static_cast<double>(tu);
        double wr = std::cos(wStep);
        double wi = std::sin(wStep);
        double cr = 1.0, ci = 0.0;
        double accR = 0.0, accI = 0.0;
        for (int n = 0; n < tu; ++n) {
            double sr = samples[n].real();
            double si = samples[n].imag();
            accR += sr * cr - si * ci;
            accI += sr * ci + si * cr;
            double ncr = cr * wr - ci * wi;
            double nci = cr * wi + ci * wr;
            cr = ncr;
            ci = nci;
        }
        outBins[static_cast<size_t>(k - kMin)] = {
            static_cast<float>(accR) * invSqrtN,
            static_cast<float>(accI) * invSqrtN
        };
    }
}

int DrmDemod::estimateIntegerCfo(Drm::Mode m,
                                 const std::vector<std::vector<std::complex<float>>>& rawSyms,
                                 int kMin, int kMax)
{
    const auto& fps = Drm::getFreqPilots(m);
    if (fps.empty() || rawSyms.size() < 4) return 0;

    int bestDk = 0;
    float bestMetric = -1.0f;

    for (int dk = -30; dk <= 30; ++dk) {
        bool inRange = true;
        for (const auto& fp : fps) {
            int k = fp.k + dk;
            if (k < kMin || k > kMax) { inRange = false; break; }
        }
        if (!inRange) continue;

        float metric = 0.0f;
        for (const auto& fp : fps) {
            int idx = (fp.k + dk) - kMin;
            // Frequency reference pilots have constant phase across consecutive symbols
            // (except Mode D k=7,21 which invert sign every symbol)
            float sign = (m == Drm::Mode::D && (fp.k == 7 || fp.k == 21)) ? -1.0f : 1.0f;
            std::complex<float> coh(0.0f, 0.0f);
            float powSum = 0.0f;
            for (size_t s = 1; s < rawSyms.size(); ++s) {
                const auto& a = rawSyms[s][static_cast<size_t>(idx)];
                const auto& b = rawSyms[s - 1][static_cast<size_t>(idx)];
                coh += (a * std::conj(b)) * sign;
                powSum += std::norm(a);
            }
            // Use magnitude |coh| so coherence is invariant to the exact inter-symbol
            // phase rotation 2*pi*dk*(Tg/Tu) induced by integer CFO dk!
            metric += std::abs(coh);
            (void)powSum;
        }
        if (metric > bestMetric) {
            bestMetric = metric;
            bestDk = dk;
        }
    }
    return bestDk;
}

int DrmDemod::detectFrameStartSymbol(Drm::Mode m,
                                     const std::vector<std::vector<std::complex<float>>>& syms,
                                     int kMin, int kMax, float& outScore)
{
    const auto& tps = Drm::getTimePilots(m);
    const auto& mp = Drm::getModeParams(m);
    int nCheck = std::min(mp.ns, static_cast<int>(syms.size()));
    if (tps.size() < 2 || nCheck <= 0) { outScore = 0.0f; return 0; }

    // Precompute differential reference pairs (adjacent time pilots within |dk| <= 4)
    struct DiffPair {
        int idxA, idxB;
        std::complex<float> refConj; // conj(P_B * conj(P_A))
    };
    std::vector<DiffPair> pairs;
    for (size_t i = 0; i + 1 < tps.size(); ++i) {
        int dk = tps[i + 1].k - tps[i].k;
        if (dk > 4) continue;
        if (tps[i].k < kMin || tps[i + 1].k > kMax) continue;
        int dPh = ((tps[i + 1].phase1024 - tps[i].phase1024) % 1024 + 1024) % 1024;
        double rad = -kDrmTwoPi * static_cast<double>(dPh) / 1024.0;
        pairs.push_back({
            tps[i].k - kMin,
            tps[i + 1].k - kMin,
            std::complex<float>(static_cast<float>(std::cos(rad)), static_cast<float>(std::sin(rad)))
        });
    }
    if (pairs.empty()) { outScore = 0.0f; return 0; }

    int bestS = 0;
    float bestScore = -1.0f;
    for (int s = 0; s < nCheck; ++s) {
        std::complex<float> sum(0.0f, 0.0f);
        float normSum = 0.0f;
        for (const auto& pr : pairs) {
            const auto& a = syms[static_cast<size_t>(s)][static_cast<size_t>(pr.idxA)];
            const auto& b = syms[static_cast<size_t>(s)][static_cast<size_t>(pr.idxB)];
            sum += (b * std::conj(a)) * pr.refConj;
            normSum += std::abs(a) * std::abs(b);
        }
        // Take magnitude so even a small residual linear timing slope across dk<=4 doesn't kill correlation
        float score = std::abs(sum) / std::max(1e-9f, normSum);
        if (score > bestScore) {
            bestScore = score;
            bestS = s;
        }
    }

    outScore = bestScore;
    return bestS;
}

void DrmDemod::equalizeFrame(const Drm::FrameCellMap& cellMap,
                             const std::vector<std::vector<std::complex<float>>>& rawFrame,
                             int kMinRaw, int kMaxRaw,
                             std::vector<std::vector<std::complex<float>>>& eqFrame,
                             std::vector<std::vector<float>>& csiFrame,
                             float& outSnrDb,
                             float& outTimingErrSamples,
                             float& outFreqErrHz)
{
    const auto& mp = Drm::getModeParams(cellMap.mode);
    const int ns = cellMap.ns;
    const int nCar = cellMap.numCarriers;
    const int kMin = cellMap.kMin;
    const int kMax = cellMap.kMax;

    // 1. Compute raw pilot channel estimates H_raw[s][k] at every pilot cell
    std::vector<std::vector<std::complex<float>>> hEst(
        static_cast<size_t>(ns), std::vector<std::complex<float>>(static_cast<size_t>(nCar), {0.0f, 0.0f}));
    std::vector<std::vector<uint8_t>> hasH(
        static_cast<size_t>(ns), std::vector<uint8_t>(static_cast<size_t>(nCar), 0));

    for (int s = 0; s < ns; ++s) {
        for (int k = kMin; k <= kMax; ++k) {
            if (k < kMinRaw || k > kMaxRaw) continue;
            const auto& ci = cellMap.at(s, k);
            if (ci.type == Drm::CellType::GainPilot ||
                ci.type == Drm::CellType::FreqPilot ||
                ci.type == Drm::CellType::TimePilot ||
                ci.type == Drm::CellType::AfsPilot)
            {
                float pNorm = std::norm(ci.pilotVal);
                if (pNorm > 1e-6f) {
                    const auto& y = rawFrame[static_cast<size_t>(s)][static_cast<size_t>(k - kMinRaw)];
                    hEst[static_cast<size_t>(s)][static_cast<size_t>(k - kMin)] = y * std::conj(ci.pilotVal) / pNorm;
                    hasH[static_cast<size_t>(s)][static_cast<size_t>(k - kMin)] = 1;
                }
            }
        }
    }

    // 2. Estimate residual linear timing phase slope across frequency (rad / carrier)
    //    and residual CFO phase drift across time (rad / symbol) from gain/freq pilots
    const int stepK = mp.x * mp.y;
    std::complex<float> freqSlopeVec(0.0f, 0.0f);
    for (int s = 0; s < ns; ++s) {
        for (int c = 0; c + stepK < nCar; ++c) {
            if (hasH[static_cast<size_t>(s)][static_cast<size_t>(c)] &&
                hasH[static_cast<size_t>(s)][static_cast<size_t>(c + stepK)]) {
                freqSlopeVec += hEst[static_cast<size_t>(s)][static_cast<size_t>(c + stepK)]
                              * std::conj(hEst[static_cast<size_t>(s)][static_cast<size_t>(c)]);
            }
        }
    }
    float phaseSlopePerK = std::arg(freqSlopeVec) / static_cast<float>(stepK);
    outTimingErrSamples = phaseSlopePerK * static_cast<float>(mp.tu) / static_cast<float>(kDrmTwoPi);

    std::complex<float> timeDriftVec(0.0f, 0.0f);
    int driftSpan = mp.y;
    for (int s = 0; s + driftSpan < ns; ++s) {
        for (int c = 0; c < nCar; ++c) {
            if (hasH[static_cast<size_t>(s)][static_cast<size_t>(c)] &&
                hasH[static_cast<size_t>(s + driftSpan)][static_cast<size_t>(c)]) {
                timeDriftVec += hEst[static_cast<size_t>(s + driftSpan)][static_cast<size_t>(c)]
                              * std::conj(hEst[static_cast<size_t>(s)][static_cast<size_t>(c)]);
            }
        }
    }
    float phaseDriftPerSym = std::arg(timeDriftVec) / static_cast<float>(driftSpan);
    outFreqErrHz = static_cast<float>(phaseDriftPerSym * mp.bbRateHz / (kDrmTwoPi * static_cast<double>(mp.ts)));

    // 3. Remove coarse timing phase ramp & temporal drift BEFORE 2D linear interpolation so H is smooth & unwrapped
    for (int s = 0; s < ns; ++s) {
        for (int c = 0; c < nCar; ++c) {
            if (!hasH[static_cast<size_t>(s)][static_cast<size_t>(c)]) continue;
            int k = kMin + c;
            float ang = -(phaseSlopePerK * static_cast<float>(k) + phaseDriftPerSym * static_cast<float>(s));
            hEst[static_cast<size_t>(s)][static_cast<size_t>(c)] *= std::complex<float>(std::cos(ang), std::sin(ang));
        }
    }

    // 4. Estimate pilot noise variance BEFORE interpolation by comparing repeated pilots in time
    double sigPowAcc = 0.0;
    double noisePowAcc = 0.0;
    int noisePairs = 0;
    for (int s = 0; s + mp.y < ns; ++s) {
        for (int c = 0; c < nCar; ++c) {
            if (hasH[static_cast<size_t>(s)][static_cast<size_t>(c)] &&
                hasH[static_cast<size_t>(s + mp.y)][static_cast<size_t>(c)]) {
                auto h1 = hEst[static_cast<size_t>(s)][static_cast<size_t>(c)];
                auto h2 = hEst[static_cast<size_t>(s + mp.y)][static_cast<size_t>(c)];
                sigPowAcc += 0.5 * (static_cast<double>(std::norm(h1)) + static_cast<double>(std::norm(h2)));
                // Pilot power boost is 2x, difference has 2x noise variance -> divide by 2, and scale by pilot boost 2
                noisePowAcc += static_cast<double>(std::norm(h2 - h1));
                noisePairs++;
            }
        }
    }

    // 5. 2D Interpolation: Pass 1 = Time interpolation along each pilot carrier column
    std::vector<std::vector<uint8_t>> hasAfterTime = hasH;
    for (int c = 0; c < nCar; ++c) {
        int prevS = -1;
        for (int s = 0; s < ns; ++s) {
            if (hasH[static_cast<size_t>(s)][static_cast<size_t>(c)]) {
                if (prevS < 0) {
                    // Extrapolate backward to s=0
                    for (int t = 0; t < s; ++t) {
                        hEst[static_cast<size_t>(t)][static_cast<size_t>(c)] = hEst[static_cast<size_t>(s)][static_cast<size_t>(c)];
                        hasAfterTime[static_cast<size_t>(t)][static_cast<size_t>(c)] = 1;
                    }
                } else if (s > prevS + 1) {
                    auto h0 = hEst[static_cast<size_t>(prevS)][static_cast<size_t>(c)];
                    auto h1 = hEst[static_cast<size_t>(s)][static_cast<size_t>(c)];
                    float invSpan = 1.0f / static_cast<float>(s - prevS);
                    for (int t = prevS + 1; t < s; ++t) {
                        float alpha = static_cast<float>(t - prevS) * invSpan;
                        hEst[static_cast<size_t>(t)][static_cast<size_t>(c)] = h0 + (h1 - h0) * alpha;
                        hasAfterTime[static_cast<size_t>(t)][static_cast<size_t>(c)] = 1;
                    }
                }
                prevS = s;
            }
        }
        if (prevS >= 0 && prevS < ns - 1) {
            for (int t = prevS + 1; t < ns; ++t) {
                hEst[static_cast<size_t>(t)][static_cast<size_t>(c)] = hEst[static_cast<size_t>(prevS)][static_cast<size_t>(c)];
                hasAfterTime[static_cast<size_t>(t)][static_cast<size_t>(c)] = 1;
            }
        }
    }

    // 6. 2D Interpolation: Pass 2 = Frequency interpolation across carriers in every symbol
    for (int s = 0; s < ns; ++s) {
        int prevC = -1;
        for (int c = 0; c < nCar; ++c) {
            if (hasAfterTime[static_cast<size_t>(s)][static_cast<size_t>(c)]) {
                if (prevC < 0) {
                    for (int j = 0; j < c; ++j) {
                        hEst[static_cast<size_t>(s)][static_cast<size_t>(j)] = hEst[static_cast<size_t>(s)][static_cast<size_t>(c)];
                    }
                } else if (c > prevC + 1) {
                    auto h0 = hEst[static_cast<size_t>(s)][static_cast<size_t>(prevC)];
                    auto h1 = hEst[static_cast<size_t>(s)][static_cast<size_t>(c)];
                    float invSpan = 1.0f / static_cast<float>(c - prevC);
                    for (int j = prevC + 1; j < c; ++j) {
                        float alpha = static_cast<float>(j - prevC) * invSpan;
                        hEst[static_cast<size_t>(s)][static_cast<size_t>(j)] = h0 + (h1 - h0) * alpha;
                    }
                }
                prevC = c;
            }
        }
        if (prevC >= 0 && prevC < nCar - 1) {
            for (int j = prevC + 1; j < nCar; ++j) {
                hEst[static_cast<size_t>(s)][static_cast<size_t>(j)] = hEst[static_cast<size_t>(s)][static_cast<size_t>(prevC)];
            }
        }
    }

    // 7. Re-apply coarse phase ramp & equalize every active carrier; compute normalized CSI
    eqFrame.assign(static_cast<size_t>(ns), std::vector<std::complex<float>>(static_cast<size_t>(nCar), {0.0f, 0.0f}));
    csiFrame.assign(static_cast<size_t>(ns), std::vector<float>(static_cast<size_t>(nCar), 0.0f));

    double meanH2 = 0.0;
    int hCount = 0;
    for (int s = 0; s < ns; ++s) {
        for (int c = 0; c < nCar; ++c) {
            int k = kMin + c;
            if (k < kMinRaw || k > kMaxRaw || Drm::isUnusedCarrier(cellMap.mode, k)) continue;
            float ang = phaseSlopePerK * static_cast<float>(k) + phaseDriftPerSym * static_cast<float>(s);
            auto h = hEst[static_cast<size_t>(s)][static_cast<size_t>(c)] * std::complex<float>(std::cos(ang), std::sin(ang));
            float h2 = std::norm(h);
            meanH2 += static_cast<double>(h2);
            hCount++;
            if (h2 > 1e-10f) {
                const auto& y = rawFrame[static_cast<size_t>(s)][static_cast<size_t>(k - kMinRaw)];
                eqFrame[static_cast<size_t>(s)][static_cast<size_t>(c)] = y * std::conj(h) / h2;
                csiFrame[static_cast<size_t>(s)][static_cast<size_t>(c)] = h2;
            }
        }
    }

    float invMeanH2 = (hCount > 0 && meanH2 > 1e-12) ? static_cast<float>(static_cast<double>(hCount) / meanH2) : 1.0f;
    for (int s = 0; s < ns; ++s) {
        for (int c = 0; c < nCar; ++c) {
            csiFrame[static_cast<size_t>(s)][static_cast<size_t>(c)] *= invMeanH2;
        }
    }

    if (noisePairs > 0 && sigPowAcc > 1e-12) {
        double snrLin = sigPowAcc / std::max(1e-12, noisePowAcc);
        outSnrDb = static_cast<float>(10.0 * std::log10(snrLin));
        outSnrDb = std::max(0.0f, std::min(38.0f, outSnrDb));
    } else {
        outSnrDb = 0.0f;
    }
}

void DrmDemod::processTransmissionFrame(Drm::Mode m, int specOcc,
                                        const std::vector<std::vector<std::complex<float>>>& frameSyms,
                                        int kMinRaw, int kMaxRaw,
                                        double /*centerFreqHz*/, const DrmConfig& cfg)
{
    const auto& mp = Drm::getModeParams(m);

    // 1. Build initial frame map (using frameIdx=1 first for FAC decode; FAC & Gain pilots are identical across frames)
    auto cellMap = Drm::buildFrameCellMap(m, specOcc, 1);
    std::vector<std::vector<std::complex<float>>> eqFrame;
    std::vector<std::vector<float>> csiFrame;
    float snrDb = 0.0f, timingErr = 0.0f, freqErrHz = 0.0f;
    equalizeFrame(cellMap, frameSyms, kMinRaw, kMaxRaw, eqFrame, csiFrame, snrDb, timingErr, freqErrHz);

    // Gently track residual timing & carrier frequency errors from pilots (negative feedback!)
    // Ideal extraction sits at `targetTiming = -cpMargin` inside the cyclic prefix:
    // if `timingErr > targetTiming`, window is too LATE -> subtract from `fineTimingPhase_` so advance decreases!
    const float targetTiming = -static_cast<float>(std::min(16, mp.tg / 4));
    const float timingDelta = timingErr - targetTiming;
    if (std::abs(timingDelta) < 12.0f) {
        fineTimingPhase_ -= 0.25 * static_cast<double>(timingDelta);
    }
    if (cfg.autoAfc && std::abs(freqErrHz) < 15.0f) {
        afcOffsetHz_ += 0.20 * static_cast<double>(freqErrHz);
    }

    lastSnrDb_ = (lastSnrDb_ <= 0.1f) ? snrDb : (0.7f * lastSnrDb_ + 0.3f * snrDb);

    // 2. Decode FAC (ETSI Clause 6.3 + 7.5.3)
    std::vector<std::complex<float>> facEq;
    std::vector<float> facCsi;
    facEq.reserve(cellMap.facCells.size());
    facCsi.reserve(cellMap.facCells.size());
    for (const auto& fc : cellMap.facCells) {
        int c = fc.k - cellMap.kMin;
        facEq.push_back(eqFrame[static_cast<size_t>(fc.s)][static_cast<size_t>(c)]);
        facCsi.push_back(csiFrame[static_cast<size_t>(fc.s)][static_cast<size_t>(c)]);
    }

    auto facBits = Drm::decodeFacCells(m, facEq, facCsi);
    Drm::FacData fac;
    bool facOk = Drm::parseFacBits(m, facBits, fac);

    if (!facOk) {
        facFailCount_++;
        badFacStreak_++;
        if (badFacStreak_ >= 4) {
            // Re-acquire from scratch and clear drifted AFC so false locks recover cleanly
            frameSyncLocked_ = false;
            modeLocked_ = false;
            afcOffsetHz_ = 0.0;
            intBinOffset_ = 0;
            symFifo_.clear();
            collectingSuperFrame_ = false;
            badFacStreak_ = 0;
        }
        // Still update constellation plot with equalized MSC cells
        lastConstI_.clear();
        lastConstQ_.clear();
        size_t stride = std::max<size_t>(1, cellMap.mscCells.size() / 400);
        for (size_t i = 0; i < cellMap.mscCells.size(); i += stride) {
            const auto& mc = cellMap.mscCells[i];
            const auto& pt = eqFrame[static_cast<size_t>(mc.s)][static_cast<size_t>(mc.k - cellMap.kMin)];
            lastConstI_.push_back(std::max(-1.6f, std::min(1.6f, pt.real())));
            lastConstQ_.push_back(std::max(-1.6f, std::min(1.6f, pt.imag())));
        }
        return;
    }

    // FAC CRC-8 PASSED!
    badFacStreak_ = 0;
    facOkCount_++;
    hasFac_ = true;
    lastFac_ = fac;

    for (int s = 0; s < fac.numServicesInFac; ++s) {
        if (fac.service[s].valid && fac.service[s].shortId >= 0 && fac.service[s].shortId < 4) {
            facServices_[fac.service[s].shortId] = fac.service[s];
        }
    }

    // Determine exact frame index within superframe (0 .. M_TF-1)
    int frameIdx = 0;
    if (fac.identity == 0 || fac.identity == 3) {
        frameIdx = 0;
    } else if (fac.identity == 2) {
        frameIdx = mp.framesPerSuperframe - 1;
    } else {
        if (m == Drm::Mode::E) {
            frameIdx = fac.toggleFlag ? 1 : 2;
        } else {
            frameIdx = 1;
        }
    }

    // If FAC revealed a different Spectrum Occupancy, update lockedSpecOcc_ and re-equalize if within raw span
    bool needRebuild = (fac.specOcc != specOcc) || (frameIdx == 0) || (m == Drm::Mode::E && frameIdx == 3);
    if (fac.specOcc != lockedSpecOcc_) {
        lockedSpecOcc_ = fac.specOcc;
        specOcc = fac.specOcc;
    }
    if (needRebuild) {
        cellMap = Drm::buildFrameCellMap(m, specOcc, frameIdx);
        if (cellMap.kMin >= kMinRaw && cellMap.kMax <= kMaxRaw) {
            equalizeFrame(cellMap, frameSyms, kMinRaw, kMaxRaw, eqFrame, csiFrame, snrDb, timingErr, freqErrHz);
        } else {
            // Next frame will automatically widen extraction range; wait for full span
            return;
        }
    }

    // Update constellation plot with equalized MSC cells
    lastConstI_.clear();
    lastConstQ_.clear();
    size_t stride = std::max<size_t>(1, cellMap.mscCells.size() / 420);
    lastConstI_.reserve(450);
    lastConstQ_.reserve(450);
    for (size_t i = 0; i < cellMap.mscCells.size(); i += stride) {
        const auto& mc = cellMap.mscCells[i];
        const auto& pt = eqFrame[static_cast<size_t>(mc.s)][static_cast<size_t>(mc.k - cellMap.kMin)];
        lastConstI_.push_back(std::max(-1.6f, std::min(1.6f, pt.real())));
        lastConstQ_.push_back(std::max(-1.6f, std::min(1.6f, pt.imag())));
    }

    // 3. Decode SDC on Frame 0 (ETSI Clause 6.4 + 7.5.2)
    if (frameIdx == 0 && !cellMap.sdcCells.empty()) {
        std::vector<std::complex<float>> sdcEq;
        std::vector<float> sdcCsi;
        sdcEq.reserve(cellMap.sdcCells.size());
        sdcCsi.reserve(cellMap.sdcCells.size());
        for (const auto& sc : cellMap.sdcCells) {
            int c = sc.k - cellMap.kMin;
            sdcEq.push_back(eqFrame[static_cast<size_t>(sc.s)][static_cast<size_t>(c)]);
            sdcCsi.push_back(csiFrame[static_cast<size_t>(sc.s)][static_cast<size_t>(c)]);
        }

        auto sdcBits = Drm::decodeSdcCells(m, specOcc, fac.sdcMode, sdcEq, sdcCsi);
        Drm::SdcData sdc;
        if (Drm::parseSdcBits(m, specOcc, fac.sdcMode, sdcBits, sdc)) {
            sdcOkCount_++;
            hasSdc_ = true;
            // Merge into lastSdc_ (preserving labels/time across AFS cycles if omitted in a single block)
            if (sdc.hasMuxDesc) {
                lastSdc_.hasMuxDesc = true;
                lastSdc_.protLevelA = sdc.protLevelA;
                lastSdc_.protLevelB = sdc.protLevelB;
                lastSdc_.numStreams = sdc.numStreams;
                for (int i = 0; i < 4; ++i) lastSdc_.streams[i] = sdc.streams[i];
            }
            for (int i = 0; i < 4; ++i) {
                if (sdc.services[i].hasLabel) lastSdc_.services[i].label = sdc.services[i].label;
                if (sdc.services[i].hasLabel) lastSdc_.services[i].hasLabel = true;
                if (!sdc.services[i].isoLanguage.empty()) lastSdc_.services[i].isoLanguage = sdc.services[i].isoLanguage;
                if (!sdc.services[i].isoCountry.empty())  lastSdc_.services[i].isoCountry  = sdc.services[i].isoCountry;
                if (sdc.audio[i].valid) lastSdc_.audio[i] = sdc.audio[i];
            }
            if (sdc.hasTime) {
                lastSdc_.hasTime = true;
                lastSdc_.utcTimeStr = sdc.utcTimeStr;
            }
            lastSdc_.crcOk = true;
            lastSdc_.afsIndex = sdc.afsIndex;
        }

        // Start collecting fresh superframe of MSC cells
        sfMscCells_.clear();
        sfMscCsi_.clear();
        collectingSuperFrame_ = true;
        expectedSuperFrameIdx_ = 0;
    }

    // 4. Collect MSC cells across all M_TF frames of the superframe
    if (collectingSuperFrame_ && frameIdx == expectedSuperFrameIdx_) {
        for (const auto& mc : cellMap.mscCells) {
            int c = mc.k - cellMap.kMin;
            sfMscCells_.push_back(eqFrame[static_cast<size_t>(mc.s)][static_cast<size_t>(c)]);
            sfMscCsi_.push_back(csiFrame[static_cast<size_t>(mc.s)][static_cast<size_t>(c)]);
        }
        expectedSuperFrameIdx_++;

        if (expectedSuperFrameIdx_ == mp.framesPerSuperframe) {
            processSuperFrameMsc(m, specOcc, cfg);
            collectingSuperFrame_ = false;
        }
    } else if (collectingSuperFrame_) {
        collectingSuperFrame_ = false;
    }
}

void DrmDemod::processSuperFrameMsc(Drm::Mode m, int specOcc, const DrmConfig& cfg) {
    if (!hasFac_ || !hasSdc_ || !lastSdc_.hasMuxDesc) return;

    const auto& mp = Drm::getModeParams(m);
    int nMux = 0, nLoss = 0;
    Drm::getMscCellCounts(m, specOcc, nMux, nLoss);
    if (nMux <= 0) return;

    const size_t needCells = static_cast<size_t>(mp.framesPerSuperframe * nMux);
    if (sfMscCells_.size() < needCells) return;

    // Total Part A bytes across all streams
    int totalBytesA = 0;
    for (int st = 0; st < lastSdc_.numStreams; ++st) {
        totalBytesA += lastSdc_.streams[st].bytesPartA;
    }

    // Select active audio service (default to selectedServiceIndex if valid, else first audio service)
    int selSid = std::max(0, std::min(3, cfg.selectedServiceIndex));
    if (!lastSdc_.audio[selSid].valid) {
        for (int sid = 0; sid < 4; ++sid) {
            if (lastSdc_.audio[sid].valid) { selSid = sid; break; }
        }
    }
    const auto& selAudio = lastSdc_.audio[selSid];

    // Configure cell de-interleaver (Clause 7.6)
    bool longInterl = (m == Drm::Mode::E) ? true : !lastFac_.shortInterleaver;
    mscDeinterleaver_.configure(nMux, longInterl, mp.interleaverDepthLong);

    auto mscParams = Drm::computeMscParams(
        m, specOcc, lastFac_.mscMode,
        lastSdc_.protLevelA, lastSdc_.protLevelB, totalBytesA);
    if (mscParams.lMux <= 0) return;

    // Configure native FDK-AAC audio decoder when audio service is valid
    if (selAudio.valid) {
        audioDecoder_.configure(m, selAudio);
    }

    // Process each of the M_TF multiplex frames in this transmission superframe
    for (int f = 0; f < mp.framesPerSuperframe; ++f) {
        size_t off = static_cast<size_t>(f * nMux);
        std::vector<std::complex<float>> rxCells(
            sfMscCells_.begin() + static_cast<ptrdiff_t>(off),
            sfMscCells_.begin() + static_cast<ptrdiff_t>(off + static_cast<size_t>(nMux)));
        std::vector<float> rxCsi(
            sfMscCsi_.begin() + static_cast<ptrdiff_t>(off),
            sfMscCsi_.begin() + static_cast<ptrdiff_t>(off + static_cast<size_t>(nMux)));

        std::vector<std::complex<float>> deintCells;
        std::vector<float> deintCsi;
        if (!mscDeinterleaver_.process(rxCells, rxCsi, deintCells, deintCsi)) {
            continue; // Still filling long interleaver delay line
        }

        // Decode MSC multiplex frame via MLC/MSD Viterbi
        auto mscBits = Drm::decodeMscCells(mscParams, deintCells, deintCsi, 2);
        if (mscBits.size() < 16) continue;
        mscDecodedCount_++;

        // Pack decoded MSC bits into bytes (MSb first, Clause 3.4)
        size_t nBytes = mscBits.size() / 8;
        std::vector<uint8_t> mscBytes(nBytes, 0);
        for (size_t b = 0; b < nBytes; ++b) {
            uint8_t v = 0;
            for (int k = 0; k < 8; ++k) {
                v = static_cast<uint8_t>((v << 1) | (mscBits[b * 8 + static_cast<size_t>(k)] & 1u));
            }
            mscBytes[b] = v;
        }

        // Slice selected audio stream's Part A and Part B bytes (Clause 6.2.3.1, Page 47)
        if (!selAudio.valid || selAudio.streamId < 0 || selAudio.streamId >= lastSdc_.numStreams) continue;
        int stId = selAudio.streamId;

        size_t offA = 0;
        for (int s = 0; s < stId; ++s) offA += static_cast<size_t>(lastSdc_.streams[s].bytesPartA);
        size_t lenA = static_cast<size_t>(lastSdc_.streams[stId].bytesPartA);

        size_t offB = static_cast<size_t>(totalBytesA);
        for (int s = 0; s < stId; ++s) offB += static_cast<size_t>(lastSdc_.streams[s].bytesPartB);
        size_t lenB = static_cast<size_t>(lastSdc_.streams[stId].bytesPartB);

        if (offA + lenA > mscBytes.size() || offB + lenB > mscBytes.size()) continue;

        // Strip trailing 4-byte Text Message channel if `textFlag == 1` (Clause 6.5, Page 79)
        size_t audioLenB = lenB;
        if (selAudio.textFlag && lenB >= 4) {
            textDecoder_.feed4Bytes(mscBytes.data() + offB + lenB - 4);
            audioLenB = lenB - 4;
        }

        // Decode audio superframe with Fraunhofer FDK-AAC -> 48 kHz float PCM!
        std::vector<float> pcm48k;
        pcm48k.reserve(19200);
        audioDecoder_.decodeLogicalFrame(
            mscBytes.data() + offA, lenA,
            mscBytes.data() + offB, audioLenB,
            pcm48k);

        if (!pcm48k.empty() && cfg.audioMode == DrmAudioMode::NativeDrmAudio) {
            pushAudioBlock(pcm48k, cfg.volume, cfg.audioEnabled);
        }
    }
}

void DrmDemod::updateSnapshotMetrics(double bbRate, double centerFreqHz, float rssiDbfs,
                                     const std::vector<float>& modeScores, const DrmConfig& cfg)
{
    std::vector<float> waveCopy;
    {
        std::lock_guard<std::mutex> alock(audioMutex_);
        waveCopy.resize(ifWave_.size());
        for (size_t i = 0; i < ifWave_.size(); ++i) {
            waveCopy[i] = ifWave_[(ifWaveIdx_ + i) % ifWave_.size()];
        }
    }

    auto decStats = audioDecoder_.getStats();

    std::lock_guard<std::mutex> lock(dataMutex_);
    const float halfSpanKhz = static_cast<float>(bbRate / 2000.0);
    for (size_t i = 0; i < 512; ++i) {
        snapshot_.specFreqKhz[i] = -halfSpanKhz + (static_cast<float>(i) / 511.0f) * (2.0f * halfSpanKhz);
    }
    snapshot_.specPowerDbfs = avgSpec_;
    snapshot_.cpCorrMetric = modeScores;
    if (!lastConstI_.empty()) {
        snapshot_.constI = lastConstI_;
        snapshot_.constQ = lastConstQ_;
    }
    snapshot_.ifAudioWave = waveCopy;

    auto& st = snapshot_.stats;
    st.timeSyncLocked  = modeLocked_;
    st.freqSyncLocked  = modeLocked_ && (frameSyncLocked_ || std::abs(afcOffsetHz_) < 2500.0);
    st.frameSyncLocked = frameSyncLocked_;
    st.ofdmLocked      = modeLocked_ && frameSyncLocked_;
    st.facValid        = hasFac_;
    st.sdcValid        = hasSdc_;
    st.mscDecoded      = (mscDecodedCount_ > 0);
    st.audioDecoding   = decStats.decodingAudio;

    st.detectedMode    = drmModeToPublic(lockedMode_);
    st.detectedSpecOcc = lockedSpecOcc_;
    st.modeName        = modeLocked_ ? modeToString(st.detectedMode) : "Searching...";
    st.cpCorrelation   = lastCpCorr_;
    st.rssiDbfs        = rssiDbfs;
    st.shoulderDb      = lastShoulderDb_;
    st.snrDb           = lastSnrDb_;
    st.cfoHz           = static_cast<float>(afcOffsetHz_);
    st.tunedFreqHz     = static_cast<uint32_t>(std::round(centerFreqHz));
    st.bandwidthKhz    = Drm::specOccToBandwidthKhz(lockedMode_, lockedSpecOcc_);

    int kMin = 0, kMax = 0;
    if (Drm::getCarrierBounds(lockedMode_, lockedSpecOcc_, kMin, kMax)) {
        int unused = (lockedMode_ == Drm::Mode::A) ? 3 : ((lockedMode_ == Drm::Mode::E) ? 0 : 1);
        st.activeCarriers = (kMax - kMin + 1) - unused;
    }

    st.framesSynced       = framesSynced_;
    st.facCrcOkCount      = facOkCount_;
    st.facCrcFailCount    = facFailCount_;
    st.sdcCrcOkCount      = sdcOkCount_;
    st.mscFramesDecoded   = mscDecodedCount_;
    st.audioFramesDecoded = decStats.auDecoded;
    st.audioCrcErrors     = decStats.auCrcErrors;
    st.textMessage        = textDecoder_.getText();
    st.utcTime            = lastSdc_.hasTime ? lastSdc_.utcTimeStr : "";

    // Build real decoded FAC/SDC metadata strings (no hardcoded/simulated guesses!)
    if (hasFac_) {
        if (lockedMode_ == Drm::Mode::E) {
            st.mscModulation = (lastFac_.mscMode == 3) ? "4-QAM SM" : "16-QAM SM";
            st.sdcModulation = (lastFac_.sdcMode == 0) ? "4-QAM (R=0.5)" : "4-QAM (R=0.25)";
            st.interleaver   = "600 ms (D=6)";
        } else {
            st.mscModulation = (lastFac_.mscMode == 3) ? "16-QAM SM" : "64-QAM SM";
            st.sdcModulation = (lastFac_.sdcMode == 1) ? "4-QAM (R=0.5)" : "16-QAM (R=0.5)";
            st.interleaver   = lastFac_.shortInterleaver ? "Short (400 ms, D=1)" : "Long (2.0 s, D=5)";
        }
    } else {
        st.mscModulation = "---";
        st.sdcModulation = "---";
        st.interleaver   = "---";
    }

    // Build real decoded service table from FAC + SDC
    st.services.clear();
    float frameDurSec = (lockedMode_ == Drm::Mode::E) ? 0.1f : 0.4f;
    for (int sid = 0; sid < 4; ++sid) {
        bool exists = facServices_[sid].valid || lastSdc_.services[sid].hasLabel || lastSdc_.audio[sid].valid;
        if (!exists) continue;
        DrmServiceEntry se;
        se.shortId = sid;
        se.serviceId = facServices_[sid].serviceId;
        se.isData = facServices_[sid].valid ? facServices_[sid].isData : !lastSdc_.audio[sid].valid;
        se.language = Drm::getLanguageName(facServices_[sid].language);
        se.programType = Drm::getProgramTypeName(facServices_[sid].descriptor);
        if (lastSdc_.services[sid].hasLabel) {
            se.label = lastSdc_.services[sid].label;
        } else {
            char idBuf[32];
            std::snprintf(idBuf, sizeof(idBuf), "Service #%d (0x%06X)", sid, se.serviceId);
            se.label = idBuf;
        }
        if (lastSdc_.audio[sid].valid) {
            const auto& ai = lastSdc_.audio[sid];
            se.streamId = ai.streamId;
            if (ai.audioCoding == 3) se.audioCodec = "xHE-AAC (USAC)";
            else if (ai.coderField == 0x1F) se.audioCodec = "AAC-LC (960)";
            else if (ai.sbrFlag && ai.audioMode == 1) se.audioCodec = "HE-AAC v2 (SBR+PS)";
            else if (ai.sbrFlag) se.audioCodec = "HE-AAC (SBR)";
            else se.audioCodec = "DRM-AAC";

            if (lastSdc_.hasMuxDesc && ai.streamId < lastSdc_.numStreams) {
                int bytes = lastSdc_.streams[ai.streamId].bytesPartA + lastSdc_.streams[ai.streamId].bytesPartB;
                se.bitrateKbps = (static_cast<float>(bytes) * 8.0f) / (frameDurSec * 1000.0f);
            }
        } else {
            se.audioCodec = "Data";
        }
        st.services.push_back(std::move(se));
    }

    int selSid = std::max(0, std::min(3, cfg.selectedServiceIndex));
    if (!lastSdc_.services[selSid].hasLabel && !st.services.empty()) {
        selSid = st.services[0].shortId;
    }

    if (lastSdc_.services[selSid].hasLabel) {
        st.serviceLabel = lastSdc_.services[selSid].label;
    } else if (hasFac_) {
        char buf[64];
        std::snprintf(buf, sizeof(buf), "DRM SId 0x%06X (Waiting SDC...)", facServices_[selSid].serviceId);
        st.serviceLabel = buf;
    } else if (modeLocked_) {
        st.serviceLabel = "(OFDM Locked - Acquiring FAC...)";
    } else {
        st.serviceLabel = "(Searching DRM...)";
    }

    st.audioCodec = !decStats.codecDescription.empty() ? decStats.codecDescription : "---";
    st.streamBitrateKbps = 0.0f;
    for (const auto& se : st.services) {
        if (se.shortId == selSid) {
            st.streamBitrateKbps = se.bitrateKbps;
            if (st.audioCodec == "---") st.audioCodec = se.audioCodec;
            break;
        }
    }
}

void DrmDemod::getSnapshot(DrmSnapshot& out) const {
    std::lock_guard<std::mutex> lock(dataMutex_);
    out = snapshot_;
}

DrmStats DrmDemod::getStats() const {
    std::lock_guard<std::mutex> lock(dataMutex_);
    return snapshot_.stats;
}

size_t DrmDemod::getAudioSamples(float* dest, size_t maxSamples) {
    std::lock_guard<std::mutex> lock(audioMutex_);
    size_t count = 0;
    while (count < maxSamples && audioReadIdx_ != audioWriteIdx_) {
        dest[count++] = audioRing_[audioReadIdx_];
        audioReadIdx_ = (audioReadIdx_ + 1) % audioRing_.size();
    }
    return count;
}

void DrmDemod::startPresetScan(DrmStandard stdFilter, DrmRegion regionFilter) {
    std::lock_guard<std::mutex> lock(scanMutex_);
    scanFilter_ = stdFilter;
    scanQueue_.clear();
    const auto& presets = getPresets();
    for (size_t i = 0; i < presets.size(); ++i) {
        bool regionMatch = (regionFilter == DrmRegion::AllRegions) || (presets[i].region == regionFilter);
        bool stdMatch    = (regionFilter != DrmRegion::AllRegions) ? true : (presets[i].standard == stdFilter);
        if (regionMatch && stdMatch) {
            scanQueue_.push_back(i);
        }
    }
    scanning_ = !scanQueue_.empty();
    scanPos_ = -1;
    scanFramesOnChannel_ = 999;
    scanResults_.clear();
}

void DrmDemod::stopPresetScan() {
    std::lock_guard<std::mutex> lock(scanMutex_);
    scanning_ = false;
}

bool DrmDemod::isScanning() const {
    std::lock_guard<std::mutex> lock(scanMutex_);
    return scanning_;
}

float DrmDemod::getScanProgress() const {
    std::lock_guard<std::mutex> lock(scanMutex_);
    if (!scanning_ || scanQueue_.empty() || scanPos_ < 0) return 0.0f;
    return std::min(1.0f, static_cast<float>(scanPos_ + 1) / static_cast<float>(scanQueue_.size()));
}

bool DrmDemod::pollScanTune(uint32_t& outFreqHz, DrmStandard& outStd, float& outBwKhz) {
    std::lock_guard<std::mutex> lock(scanMutex_);
    if (!scanning_) return false;
    if (scanPos_ >= 0 && scanFramesOnChannel_ < 4) return false;

    const auto& presets = getPresets();
    if (scanPos_ >= 0 && scanPos_ < static_cast<int>(scanQueue_.size())) {
        const auto& p = presets[scanQueue_[static_cast<size_t>(scanPos_)]];
        DrmStats st = getStats();
        DrmScanEntry e;
        e.label = p.name;
        e.freqHz = p.freqHz;
        e.standard = p.standard;
        e.rssiDbfs = st.rssiDbfs;
        e.cpCorrelation = st.cpCorrelation;
        e.snrDb = st.snrDb;
        e.detectedMode = st.detectedMode;
        e.ofdmLocked = st.ofdmLocked;
        e.facValid = st.facValid;
        e.decodedLabel = st.serviceLabel;
        scanResults_.push_back(e);
    }

    scanPos_++;
    if (scanPos_ >= static_cast<int>(scanQueue_.size())) {
        scanning_ = false;
        return false;
    }

    const auto& nextP = presets[scanQueue_[static_cast<size_t>(scanPos_)]];
    outFreqHz = nextP.freqHz;
    outStd = nextP.standard;
    outBwKhz = nextP.bandwidthKhz;
    scanFramesOnChannel_ = 0;
    return true;
}

void DrmDemod::notifyScanTuned() {
    reset();
    std::lock_guard<std::mutex> lock(scanMutex_);
    scanFramesOnChannel_ = 0;
}

std::vector<DrmScanEntry> DrmDemod::getScanResults() const {
    std::lock_guard<std::mutex> lock(scanMutex_);
    return scanResults_;
}

} // namespace RTLSDR
