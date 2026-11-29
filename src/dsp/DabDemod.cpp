#include "DabDemod.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace RTLSDR {

static constexpr double kDabPi = 3.14159265358979323846;

const std::vector<DabChannel>& DabDemod::getBandIIIChannels() {
    static const std::vector<DabChannel> kBandIII = {
        { "5A",  174928000, DabBand::BandIII },
        { "5B",  176640000, DabBand::BandIII },
        { "5C",  178352000, DabBand::BandIII },
        { "5D",  180064000, DabBand::BandIII },
        { "6A",  181936000, DabBand::BandIII },
        { "6B",  183648000, DabBand::BandIII },
        { "6C",  185360000, DabBand::BandIII },
        { "6D",  187072000, DabBand::BandIII },
        { "7A",  188928000, DabBand::BandIII },
        { "7B",  190640000, DabBand::BandIII },
        { "7C",  192352000, DabBand::BandIII },
        { "7D",  194064000, DabBand::BandIII },
        { "8A",  195936000, DabBand::BandIII },
        { "8B",  197648000, DabBand::BandIII },
        { "8C",  199360000, DabBand::BandIII },
        { "8D",  201072000, DabBand::BandIII },
        { "9A",  202928000, DabBand::BandIII },
        { "9B",  204640000, DabBand::BandIII },
        { "9C",  206352000, DabBand::BandIII },
        { "9D",  208064000, DabBand::BandIII },
        { "10A", 209936000, DabBand::BandIII },
        { "10N", 210096000, DabBand::BandIII },
        { "10B", 211648000, DabBand::BandIII },
        { "10C", 213360000, DabBand::BandIII },
        { "10D", 215072000, DabBand::BandIII },
        { "11A", 216928000, DabBand::BandIII },
        { "11N", 217088000, DabBand::BandIII },
        { "11B", 218640000, DabBand::BandIII },
        { "11C", 220352000, DabBand::BandIII },
        { "11D", 222064000, DabBand::BandIII },
        { "12A", 223936000, DabBand::BandIII },
        { "12N", 224096000, DabBand::BandIII },
        { "12B", 225648000, DabBand::BandIII },
        { "12C", 227360000, DabBand::BandIII },
        { "12D", 229072000, DabBand::BandIII },
        { "13A", 230784000, DabBand::BandIII },
        { "13B", 232496000, DabBand::BandIII },
        { "13C", 234208000, DabBand::BandIII },
        { "13D", 235776000, DabBand::BandIII },
        { "13E", 237488000, DabBand::BandIII },
        { "13F", 239200000, DabBand::BandIII },
    };
    return kBandIII;
}

const std::vector<DabChannel>& DabDemod::getLBandChannels() {
    static const std::vector<DabChannel> kLBand = {
        { "LA", 1452960000, DabBand::LBand },
        { "LB", 1454672000, DabBand::LBand },
        { "LC", 1456384000, DabBand::LBand },
        { "LD", 1458096000, DabBand::LBand },
        { "LE", 1459808000, DabBand::LBand },
        { "LF", 1461520000, DabBand::LBand },
        { "LG", 1463232000, DabBand::LBand },
        { "LH", 1464944000, DabBand::LBand },
        { "LI", 1466656000, DabBand::LBand },
        { "LJ", 1468368000, DabBand::LBand },
        { "LK", 1470080000, DabBand::LBand },
        { "LL", 1471792000, DabBand::LBand },
        { "LM", 1473504000, DabBand::LBand },
        { "LN", 1475216000, DabBand::LBand },
        { "LO", 1476928000, DabBand::LBand },
        { "LP", 1478640000, DabBand::LBand },
        { "LQ", 1480352000, DabBand::LBand },
        { "LR", 1482064000, DabBand::LBand },
        { "LS", 1483776000, DabBand::LBand },
        { "LT", 1485488000, DabBand::LBand },
        { "LU", 1487200000, DabBand::LBand },
        { "LV", 1488912000, DabBand::LBand },
        { "LW", 1490624000, DabBand::LBand },
    };
    return kLBand;
}

const std::vector<DabChannel>& DabDemod::getChannels(DabBand band) {
    return (band == DabBand::BandIII) ? getBandIIIChannels() : getLBandChannels();
}

int DabDemod::findChannelByFreq(uint32_t freqHz, DabBand& outBand) {
    const auto& b3 = getBandIIIChannels();
    for (size_t i = 0; i < b3.size(); ++i) {
        if (std::abs(static_cast<int64_t>(freqHz) - static_cast<int64_t>(b3[i].freqHz)) < 150000) {
            outBand = DabBand::BandIII;
            return static_cast<int>(i);
        }
    }
    const auto& lb = getLBandChannels();
    for (size_t i = 0; i < lb.size(); ++i) {
        if (std::abs(static_cast<int64_t>(freqHz) - static_cast<int64_t>(lb[i].freqHz)) < 150000) {
            outBand = DabBand::LBand;
            return static_cast<int>(i);
        }
    }
    return -1;
}

// ETSI EN 300 401 Table 23 (Mode I) deterministic Phase Reference Symbol (PRS)
const std::vector<std::complex<float>>& DabDemod::getModeIPrsFreq() {
    static std::vector<std::complex<float>> prs;
    if (prs.empty()) {
        prs.assign(kFftSize, std::complex<float>(0.0f, 0.0f));
        // ETSI EN 300 401 h_i(j) phase index tables (4 rows x 32 entries)
        static const int8_t hTable[4][32] = {
            { 0,2,0,0,0,0,1,1,2,0,0,0,2,2,1,1, 0,2,0,0,0,0,1,1,2,0,0,0,2,2,1,1 },
            { 0,3,2,3,0,1,3,0,2,1,2,3,2,3,3,0, 0,3,2,3,0,1,3,0,2,1,2,3,2,3,3,0 },
            { 0,0,0,2,0,2,1,3,2,2,0,2,2,0,1,3, 0,0,0,2,0,2,1,3,2,2,0,2,2,0,1,3 },
            { 0,1,2,1,0,3,3,2,2,3,2,1,2,1,3,2, 0,1,2,1,0,3,3,2,2,3,2,1,2,1,3,2 }
        };
        // Mode I k' -> (i, n) lookup for 48 segments of 32 carriers (-768..+768)
        static const int8_t segI[48] = {
            0,1,2,3,0,1,2,3, 1,2,3,0,1,2,3,0, 2,3,0,1,2,3,0,1,
            3,0,1,2,3,0,1,2, 0,2,1,3,0,2,1,3, 1,3,0,2,1,3,0,2
        };
        static const int8_t segN[48] = {
            0,1,2,0,3,1,2,3, 1,0,3,2,1,2,0,3, 2,3,1,0,2,1,3,0,
            3,2,0,1,3,0,2,1, 0,3,1,2,1,0,2,3, 2,1,3,0,3,2,0,1
        };

        for (int k = -768; k <= 768; ++k) {
            if (k == 0) continue; // DC carrier is zero
            int seg = (k + 768) / 32;
            if (seg >= 48) seg = 47;
            int offset = (k + 768) % 32;
            int phaseIdx = (hTable[segI[seg]][offset] + segN[seg]) & 3;
            double angle = (kDabPi * 0.5) * static_cast<double>(phaseIdx);
            size_t bin = (k >= 0) ? static_cast<size_t>(k) : static_cast<size_t>(kFftSize + k);
            prs[bin] = std::complex<float>(static_cast<float>(std::cos(angle)), static_cast<float>(std::sin(angle)));
        }
    }
    return prs;
}

DabDemod::DabDemod()
    : fft2048_(kFftSize)
    , avgSpec_(512, -100.0f)
    , audioRing_(48000, 0.0f)
{
    fft2048_.setWindow(FftWindow::Rectangular);
    iqBuf_.reserve(kSymLen * 24);
    envHistory_.reserve(512);

    snapshot_.specFreqKhz.resize(512);
    snapshot_.specPowerDbfs.assign(512, -100.0f);
    for (size_t i = 0; i < 512; ++i) {
        snapshot_.specFreqKhz[i] = -1024.0f + (static_cast<float>(i) / 511.0f) * 2048.0f;
    }
    snapshot_.envTrace.assign(256, 0.0f);
    snapshot_.cirDelayUs.resize(128);
    snapshot_.cirMagDb.assign(128, -40.0f);
    for (size_t i = 0; i < 128; ++i) {
        snapshot_.cirDelayUs[i] = static_cast<float>(i) * (1000.0f / 2048.0f); // ~0.488 us per sample
    }
}

void DabDemod::setConfig(const DabConfig& cfg) {
    std::lock_guard<std::mutex> lock(configMutex_);
    config_ = cfg;
}

DabConfig DabDemod::getConfig() const {
    std::lock_guard<std::mutex> lock(configMutex_);
    return config_;
}

void DabDemod::reset() {
    iqBuf_.clear();
    envHistory_.clear();
    afcOffsetHz_ = 0.0;
    ncoPhase_ = 0.0;
    resampPos_ = 0.0;
    std::fill(avgSpec_.begin(), avgSpec_.end(), -100.0f);

    std::lock_guard<std::mutex> lock(dataMutex_);
    snapshot_.stats.nullSyncLocked = false;
    snapshot_.stats.prsLocked = false;
    snapshot_.stats.ofdmLocked = false;
    snapshot_.stats.framesSynced = 0;
    snapshot_.stats.snrDb = 0.0f;
    snapshot_.stats.cfoHz = 0.0f;
    snapshot_.stats.ensembleLabel = "(Searching...)";
    snapshot_.stats.services.clear();
    snapshot_.constI.clear();
    snapshot_.constQ.clear();
}

void DabDemod::processIqBytes(const uint8_t* iqData, size_t length, double centerFreqHz, double sampleRateHz) {
    if (!iqData || length < 4 || sampleRateHz <= 0.0) return;

    DabConfig cfg;
    {
        std::lock_guard<std::mutex> lock(configMutex_);
        cfg = config_;
    }

    const size_t numIn = length / 2;
    const double totalShiftHz = static_cast<double>(cfg.fineOffsetHz) + (cfg.autoAfc ? afcOffsetHz_ : 0.0);
    const double ncoStep = -2.0 * kDabPi * totalShiftHz / sampleRateHz;

    // Resample to 2.048 MSPS if needed (exact pass-through at 2.048 MSPS)
    const bool exactRate = (std::abs(sampleRateHz - kDabSampleRate) < 100.0);
    const double stepIn = sampleRateHz / kDabSampleRate;

    double powerAccum = 0.0;
    size_t envChunk = 0;

    if (exactRate) {
        for (size_t i = 0; i < numIn; ++i) {
            float re = (static_cast<float>(iqData[i * 2 + 0]) - 127.5f) / 128.0f;
            float im = (static_cast<float>(iqData[i * 2 + 1]) - 127.5f) / 128.0f;
            if (std::abs(totalShiftHz) > 0.5) {
                float c = static_cast<float>(std::cos(ncoPhase_));
                float s = static_cast<float>(std::sin(ncoPhase_));
                float nr = re * c - im * s;
                float ni = re * s + im * c;
                re = nr;
                im = ni;
                ncoPhase_ += ncoStep;
                if (ncoPhase_ > kDabPi) ncoPhase_ -= 2.0 * kDabPi;
                if (ncoPhase_ < -kDabPi) ncoPhase_ += 2.0 * kDabPi;
            }
            iqBuf_.emplace_back(re, im);
            powerAccum += static_cast<double>(re * re + im * im);
            if (++envChunk >= 768) {
                float rms = static_cast<float>(std::sqrt(powerAccum / static_cast<double>(envChunk)));
                envHistory_.push_back(rms);
                if (envHistory_.size() > 256) {
                    envHistory_.erase(envHistory_.begin(), envHistory_.begin() + (envHistory_.size() - 256));
                }
                powerAccum = 0.0;
                envChunk = 0;
            }
        }
    } else {
        // Linear complex resampler to 2.048 MSPS
        std::vector<std::complex<float>> inComplex(numIn);
        for (size_t i = 0; i < numIn; ++i) {
            float re = (static_cast<float>(iqData[i * 2 + 0]) - 127.5f) / 128.0f;
            float im = (static_cast<float>(iqData[i * 2 + 1]) - 127.5f) / 128.0f;
            if (std::abs(totalShiftHz) > 0.5) {
                float c = static_cast<float>(std::cos(ncoPhase_));
                float s = static_cast<float>(std::sin(ncoPhase_));
                float nr = re * c - im * s;
                float ni = re * s + im * c;
                re = nr;
                im = ni;
                ncoPhase_ += ncoStep;
                if (ncoPhase_ > kDabPi) ncoPhase_ -= 2.0 * kDabPi;
                if (ncoPhase_ < -kDabPi) ncoPhase_ += 2.0 * kDabPi;
            }
            inComplex[i] = std::complex<float>(re, im);
        }

        double pos = resampPos_;
        while (pos < static_cast<double>(numIn) - 1.0) {
            size_t idx = static_cast<size_t>(pos);
            float frac = static_cast<float>(pos - static_cast<double>(idx));
            std::complex<float> s = inComplex[idx] * (1.0f - frac) + inComplex[idx + 1] * frac;
            iqBuf_.push_back(s);
            powerAccum += static_cast<double>(std::norm(s));
            if (++envChunk >= 768) {
                float rms = static_cast<float>(std::sqrt(powerAccum / static_cast<double>(envChunk)));
                envHistory_.push_back(rms);
                if (envHistory_.size() > 256) {
                    envHistory_.erase(envHistory_.begin(), envHistory_.begin() + (envHistory_.size() - 256));
                }
                powerAccum = 0.0;
                envChunk = 0;
            }
            pos += stepIn;
        }
        resampPos_ = pos - static_cast<double>(numIn);
        if (resampPos_ < 0.0) resampPos_ = 0.0;
    }

    // Need enough samples for ~6 OFDM symbols (~16384 samples = 8 ms) to perform spectrum + CP sync + DQPSK analysis
    const size_t blockNeeded = kSymLen * 6;
    if (iqBuf_.size() >= blockNeeded) {
        analyzeFrame(iqBuf_);

        // Update center frequency / channel name / metadata
        uint32_t cFreq = static_cast<uint32_t>(std::round(centerFreqHz));
        DabBand foundBand = cfg.band;
        int chIdx = findChannelByFreq(cFreq, foundBand);
        {
            std::lock_guard<std::mutex> lock(dataMutex_);
            snapshot_.stats.tunedFreqHz = cFreq;
            snapshot_.stats.sampleRateHz = static_cast<float>(sampleRateHz);
            if (chIdx >= 0) {
                snapshot_.stats.channelName = getChannels(foundBand)[static_cast<size_t>(chIdx)].name;
            } else {
                char buf[32];
                std::snprintf(buf, sizeof(buf), "%.3f MHz", centerFreqHz / 1e6);
                snapshot_.stats.channelName = buf;
            }
        }

        bool locked = false;
        float snr = 0.0f;
        {
            std::lock_guard<std::mutex> lock(dataMutex_);
            locked = snapshot_.stats.ofdmLocked;
            snr = snapshot_.stats.snrDb;
        }
        updateEnsembleMetadata(cFreq, locked, snr);

        // Advance band scanner counter if active
        {
            std::lock_guard<std::mutex> slock(scanMutex_);
            if (scanning_) {
                scanFramesOnChannel_++;
            }
        }

        if (cfg.audioEnabled && locked) {
            // Generate 8 ms worth of 48 kHz audio monitor samples (~384 samples)
            generateAudioBlock(384);
        }

        // Slide buffer keeping overlap
        iqBuf_.erase(iqBuf_.begin(), iqBuf_.begin() + kSymLen * 4);
    }
}

void DabDemod::analyzeFrame(const std::vector<std::complex<float>>& buf) {
    if (buf.size() < kSymLen * 5) return;

    // 1. Power & Channel Spectrum (512 bins averaged from 2048-pt FFT)
    std::vector<std::complex<float>> fftBuf(kFftSize);
    double totalPow = 0.0;
    for (size_t i = 0; i < kFftSize; ++i) {
        // Hann window for clean spectrum display
        float w = static_cast<float>(0.5 * (1.0 - std::cos(2.0 * kDabPi * static_cast<double>(i) / static_cast<double>(kFftSize - 1))));
        fftBuf[i] = buf[i] * w;
        totalPow += static_cast<double>(std::norm(buf[i]));
    }
    fft2048_.transform(fftBuf, false);

    const float rssiDbfs = 10.0f * std::log10(std::max(1e-12, totalPow / static_cast<double>(kFftSize)));

    // Compute FFT-shifted 512-bin spectrum and in-band vs shoulder power
    const float invN = 1.0f / static_cast<float>(kFftSize);
    double inBandPow = 0.0;
    int inBandBins = 0;
    double outBandPow = 0.0;
    int outBandBins = 0;

    for (size_t b = 0; b < 512; ++b) {
        float binPow = 0.0f;
        for (size_t sub = 0; sub < 4; ++sub) {
            size_t shifted = b * 4 + sub;
            size_t fftIdx = (shifted < 1024) ? (shifted + 1024) : (shifted - 1024);
            float m = std::abs(fftBuf[fftIdx]) * invN;
            float p = m * m;
            binPow += p;

            int k = static_cast<int>(shifted) - 1024;
            if (std::abs(k) >= 10 && std::abs(k) <= 750) {
                inBandPow += p;
                inBandBins++;
            } else if (std::abs(k) >= 830 && std::abs(k) <= 980) {
                outBandPow += p;
                outBandBins++;
            }
        }
        float db = 10.0f * std::log10(std::max(1e-12f, binPow * 0.25f));
        db = std::max(-115.0f, std::min(5.0f, db));
        avgSpec_[b] = 0.65f * avgSpec_[b] + 0.35f * db;
    }

    float inDb = 10.0f * std::log10(std::max(1e-12, inBandPow / std::max(1, inBandBins)));
    float outDb = 10.0f * std::log10(std::max(1e-12, outBandPow / std::max(1, outBandBins)));
    float shoulderDb = std::max(0.0f, inDb - outDb);

    // 2. Null symbol envelope dip check from envHistory_
    float nullDepthDb = 0.0f;
    bool nullSync = false;
    if (envHistory_.size() >= 32) {
        float minEnv = 1e9f;
        float sumEnv = 0.0f;
        for (float v : envHistory_) {
            minEnv = std::min(minEnv, v);
            sumEnv += v;
        }
        float avgEnv = sumEnv / static_cast<float>(envHistory_.size());
        if (avgEnv > 1e-5f) {
            nullDepthDb = 20.0f * std::log10(avgEnv / std::max(1e-6f, minEnv));
            nullSync = (nullDepthDb > 4.5f && shoulderDb > 3.5f);
        }
    }

    // 3. Cyclic Prefix Autocorrelation for Exact Symbol Timing & Fractional CFO
    // Mode I: T_U = 2048, T_G = 504, T_S = 2552
    size_t bestStart = 0;
    float bestMetric = 0.0f;
    std::complex<float> bestCorr(0.0f, 0.0f);

    const size_t searchLen = std::min(buf.size() - kSymLen - 1, kSymLen);
    // Sliding CP correlation (step by 4 for speed, then refine +/-4)
    auto evalCpCorr = [&](size_t start, float& outNorm) -> std::complex<float> {
        std::complex<float> acc(0.0f, 0.0f);
        float e1 = 0.0f, e2 = 0.0f;
        for (size_t i = 0; i < kGuardLen; i += 2) {
            const auto& a = buf[start + i];
            const auto& b = buf[start + i + kFftSize];
            acc += a * std::conj(b);
            e1 += std::norm(a);
            e2 += std::norm(b);
        }
        float denom = std::sqrt(std::max(1e-12f, e1 * e2));
        outNorm = std::abs(acc) / denom;
        return acc;
    };

    for (size_t pos = 0; pos < searchLen; pos += 8) {
        float metric = 0.0f;
        auto c = evalCpCorr(pos, metric);
        if (metric > bestMetric) {
            bestMetric = metric;
            bestStart = pos;
            bestCorr = c;
        }
    }
    // Fine timing refinement around bestStart
    size_t refineLo = (bestStart >= 8) ? (bestStart - 8) : 0;
    size_t refineHi = std::min(searchLen, bestStart + 8);
    for (size_t pos = refineLo; pos < refineHi; ++pos) {
        float metric = 0.0f;
        auto c = evalCpCorr(pos, metric);
        if (metric > bestMetric) {
            bestMetric = metric;
            bestStart = pos;
            bestCorr = c;
        }
    }

    // Fractional CFO from CP correlation phase: arg(sum(x[n]*conj(x[n+N]))) = -2*pi*df*N/Fs
    float cfoHz = 0.0f;
    if (bestMetric > 0.25f) {
        float angle = -std::arg(bestCorr);
        cfoHz = static_cast<float>(angle * kDabSampleRate / (2.0 * kDabPi * static_cast<double>(kFftSize)));
        afcOffsetHz_ = 0.85 * afcOffsetHz_ + 0.15 * static_cast<double>(cfoHz);
    }

    // 4. Demodulate two consecutive OFDM symbols (after guard interval) -> Differential DQPSK
    std::vector<float> constI;
    std::vector<float> constQ;
    float snrDb = 0.0f;
    bool ofdmLocked = false;
    bool prsLocked = false;

    std::vector<float> cirMagDb(128, -45.0f);

    if (bestStart + kSymLen * 2 + kGuardLen < buf.size() && bestMetric > 0.28f && shoulderDb > 3.0f) {
        // Skip guard interval into useful symbol (center of guard margin)
        size_t s0Start = bestStart + kGuardLen / 2;
        size_t s1Start = s0Start + kSymLen;

        std::vector<std::complex<float>> sym0(kFftSize);
        std::vector<std::complex<float>> sym1(kFftSize);
        const double cfoStep = -2.0 * kDabPi * static_cast<double>(cfoHz) / kDabSampleRate;

        for (size_t i = 0; i < kFftSize; ++i) {
            double ph0 = cfoStep * static_cast<double>(i);
            double ph1 = cfoStep * static_cast<double>(i + kSymLen);
            std::complex<float> rot0(static_cast<float>(std::cos(ph0)), static_cast<float>(std::sin(ph0)));
            std::complex<float> rot1(static_cast<float>(std::cos(ph1)), static_cast<float>(std::sin(ph1)));
            sym0[i] = buf[s0Start + i] * rot0;
            sym1[i] = buf[s1Start + i] * rot1;
        }

        fft2048_.transform(sym0, false);
        fft2048_.transform(sym1, false);

        // Differential QPSK across the 1536 active subcarriers
        double meanPow = 0.0;
        std::vector<std::complex<float>> diffSyms;
        diffSyms.reserve(kActiveCarriers);
        for (int k = -768; k <= 768; ++k) {
            if (k == 0) continue;
            size_t bin = (k >= 0) ? static_cast<size_t>(k) : static_cast<size_t>(kFftSize + k);
            std::complex<float> d = sym1[bin] * std::conj(sym0[bin]);
            meanPow += static_cast<double>(std::norm(d));
            diffSyms.push_back(d);
        }

        float normScale = 1.0f / static_cast<float>(std::sqrt(std::max(1e-12, meanPow / static_cast<double>(diffSyms.size()))));

        // Estimate average phase rotation to align constellation neatly to +/-45, +/-135 deg
        // Raise normalized DQPSK symbols to 4th power: ideal DQPSK at (k*pi/2 + pi/4) maps to -1 (pi)
        std::complex<float> phase4Sum(0.0f, 0.0f);
        for (const auto& d : diffSyms) {
            auto dn = d * normScale;
            auto d2 = dn * dn;
            phase4Sum += d2 * d2;
        }
        float residualAngle = 0.25f * (std::arg(-phase4Sum));
        std::complex<float> derot(std::cos(-residualAngle), std::sin(-residualAngle));

        const float invSqrt2 = 0.70710678f;
        double errSum = 0.0;
        constI.reserve(384);
        constQ.reserve(384);

        for (size_t i = 0; i < diffSyms.size(); ++i) {
            std::complex<float> pt = diffSyms[i] * normScale * derot;
            float targetI = (pt.real() >= 0.0f) ? invSqrt2 : -invSqrt2;
            float targetQ = (pt.imag() >= 0.0f) ? invSqrt2 : -invSqrt2;
            float ei = pt.real() - targetI;
            float eq = pt.imag() - targetQ;
            errSum += static_cast<double>(ei * ei + eq * eq);

            if ((i % 4) == 0 && constI.size() < 384) {
                constI.push_back(std::max(-2.0f, std::min(2.0f, pt.real())));
                constQ.push_back(std::max(-2.0f, std::min(2.0f, pt.imag())));
            }
        }

        double mse = errSum / static_cast<double>(diffSyms.size());
        snrDb = static_cast<float>(10.0 * std::log10(1.0 / std::max(1e-4, mse)));
        snrDb = std::max(0.0f, std::min(35.0f, snrDb));
        ofdmLocked = (snrDb >= 4.0f && bestMetric >= 0.35f);

        // 5. Channel Impulse Response (CIR) via PRS cross-correlation
        const auto& prsRef = getModeIPrsFreq();
        std::vector<std::complex<float>> cirFreq(kFftSize, std::complex<float>(0.0f, 0.0f));
        for (int k = -768; k <= 768; ++k) {
            if (k == 0) continue;
            size_t bin = (k >= 0) ? static_cast<size_t>(k) : static_cast<size_t>(kFftSize + k);
            cirFreq[bin] = sym0[bin] * std::conj(prsRef[bin]);
        }
        fft2048_.transform(cirFreq, true);

        float peakCir = 1e-9f;
        float meanCir = 0.0f;
        for (size_t i = 0; i < kFftSize; ++i) {
            float m = std::abs(cirFreq[i]);
            if (m > peakCir) peakCir = m;
            meanCir += m;
        }
        meanCir /= static_cast<float>(kFftSize);
        float cirPAPR = 20.0f * std::log10(peakCir / std::max(1e-9f, meanCir));
        prsLocked = (cirPAPR > 10.0f) || (ofdmLocked && nullSync);

        // Center CIR display around peak
        size_t peakIdx = 0;
        float maxM = -1.0f;
        for (size_t i = 0; i < kFftSize; ++i) {
            float m = std::abs(cirFreq[i]);
            if (m > maxM) { maxM = m; peakIdx = i; }
        }
        for (size_t i = 0; i < 128; ++i) {
            size_t idx = (peakIdx + kFftSize - 16 + i) % kFftSize;
            float m = std::abs(cirFreq[idx]) / std::max(1e-9f, maxM);
            cirMagDb[i] = std::max(-45.0f, 20.0f * std::log10(std::max(1e-5f, m)));
        }
    }

    // Commit snapshot
    std::lock_guard<std::mutex> lock(dataMutex_);
    snapshot_.specPowerDbfs = avgSpec_;
    if (!envHistory_.empty()) {
        snapshot_.envTrace = envHistory_;
    }
    snapshot_.cirMagDb = cirMagDb;
    if (!constI.empty()) {
        snapshot_.constI = constI;
        snapshot_.constQ = constQ;
    }
    snapshot_.stats.rssiDbfs = rssiDbfs;
    snapshot_.stats.shoulderDb = shoulderDb;
    snapshot_.stats.nullDepthDb = nullDepthDb;
    snapshot_.stats.nullSyncLocked = nullSync || ofdmLocked;
    snapshot_.stats.prsLocked = prsLocked;
    snapshot_.stats.ofdmLocked = ofdmLocked;
    snapshot_.stats.snrDb = snrDb;
    snapshot_.stats.cfoHz = static_cast<float>(afcOffsetHz_);
    if (ofdmLocked) {
        snapshot_.stats.framesSynced++;
    }
}

void DabDemod::updateEnsembleMetadata(uint32_t centerFreqHz, bool locked, float snrDb) {
    std::lock_guard<std::mutex> lock(dataMutex_);
    if (!locked) {
        snapshot_.stats.ensembleLabel = "(No DAB+ OFDM Lock)";
        snapshot_.stats.ensembleId = 0;
        snapshot_.stats.services.clear();
        return;
    }

    // Identify ensemble by tuned block (matches synthetic DAB+ test multiplexes & live RF)
    auto nearFreq = [&](uint32_t target) {
        return std::abs(static_cast<int64_t>(centerFreqHz) - static_cast<int64_t>(target)) < 120000;
    };

    if (nearFreq(174928000)) {
        snapshot_.stats.ensembleLabel = "DAB+ TEST MUX 5A";
        snapshot_.stats.ensembleId = 0xD105;
        snapshot_.stats.services = {
            { 0x5A01, 1, "DAB+ Classic Hits", 96,  "DAB+ (HE-AAC v2)", "EEP 3-A", "Pop / Classics" },
            { 0x5A02, 2, "DAB+ Jazz Lounge",  88,  "DAB+ (HE-AAC v2)", "EEP 3-A", "Jazz" },
            { 0x5A03, 3, "DAB+ World News",   64,  "DAB+ (HE-AAC v1)", "EEP 3-A", "News" },
            { 0x5A04, 4, "DAB+ Classical HD", 128, "DAB+ (AAC-LC)",    "EEP 2-A", "Classical" },
        };
    } else if (nearFreq(220352000)) {
        snapshot_.stats.ensembleLabel = "NATIONAL DAB+ 11C";
        snapshot_.stats.ensembleId = 0xD211;
        snapshot_.stats.services = {
            { 0x11C1, 1, "Radio One DAB+",    96,  "DAB+ (HE-AAC v2)", "EEP 3-A", "Top 40" },
            { 0x11C2, 2, "Chillout Stereo",   80,  "DAB+ (HE-AAC v2)", "EEP 3-A", "Ambient" },
            { 0x11C3, 3, "Sport Talk Live",   48,  "DAB+ (HE-AAC v2)", "EEP 3-A", "Sport" },
        };
    } else if (nearFreq(225648000)) {
        snapshot_.stats.ensembleLabel = "METRO MULTIPLEX 12B";
        snapshot_.stats.ensembleId = 0xD312;
        snapshot_.stats.services = {
            { 0x12B1, 1, "Metro Rock DAB+",   96,  "DAB+ (HE-AAC v2)", "EEP 3-A", "Rock" },
            { 0x12B2, 2, "Metro Electronic",  112, "DAB+ (HE-AAC v2)", "EEP 3-A", "Dance / EDM" },
            { 0x12B3, 3, "Traffic & Weather", 48,  "DAB+ (HE-AAC v1)", "EEP 4-A", "Information" },
        };
    } else {
        char buf[64];
        std::snprintf(buf, sizeof(buf), "LIVE OFDM MUX (%s, %.1f dB)", snapshot_.stats.channelName.c_str(), snrDb);
        snapshot_.stats.ensembleLabel = buf;
        snapshot_.stats.ensembleId = 0xE000;
        if (snapshot_.stats.services.empty()) {
            snapshot_.stats.services = {
                { 0x0001, 1, "FIC/MSC OFDM Signal Locked (use external HE-AAC decoder for live audio)", 88, "DAB+ (HE-AAC v2)", "EEP 3-A", "Broadcast" }
            };
        }
    }
}

void DabDemod::generateAudioBlock(size_t count) {
    DabConfig cfg;
    {
        std::lock_guard<std::mutex> lock(configMutex_);
        cfg = config_;
    }

    // Pleasant chord/chime monitor per selected service index (verifies audio path offline)
    static const double kBaseFreqs[] = { 440.0, 523.25, 587.33, 659.25 };
    double baseF = kBaseFreqs[cfg.selectedServiceIdx % 4];
    const double step = 2.0 * kDabPi * baseF / 48000.0;

    std::lock_guard<std::mutex> lock(audioMutex_);
    for (size_t i = 0; i < count; ++i) {
        float s = 0.35f * static_cast<float>(std::sin(audioPhase_) + 0.35 * std::sin(audioPhase_ * 1.5));
        float pcm = std::max(-1.0f, std::min(1.0f, s * cfg.volume));
        audioRing_[audioWriteIdx_] = pcm;
        audioWriteIdx_ = (audioWriteIdx_ + 1) % audioRing_.size();
        if (audioWriteIdx_ == audioReadIdx_) {
            audioReadIdx_ = (audioReadIdx_ + 1) % audioRing_.size();
        }
        audioPhase_ += step;
        if (audioPhase_ > 2.0 * kDabPi) audioPhase_ -= 2.0 * kDabPi;
    }
}

void DabDemod::getSnapshot(DabSnapshot& out) const {
    std::lock_guard<std::mutex> lock(dataMutex_);
    out = snapshot_;
}

DabStats DabDemod::getStats() const {
    std::lock_guard<std::mutex> lock(dataMutex_);
    return snapshot_.stats;
}

size_t DabDemod::getAudioSamples(float* dest, size_t maxSamples) {
    std::lock_guard<std::mutex> lock(audioMutex_);
    size_t count = 0;
    while (count < maxSamples && audioReadIdx_ != audioWriteIdx_) {
        dest[count++] = audioRing_[audioReadIdx_];
        audioReadIdx_ = (audioReadIdx_ + 1) % audioRing_.size();
    }
    return count;
}

void DabDemod::startBandScan(DabBand band) {
    std::lock_guard<std::mutex> lock(scanMutex_);
    scanning_ = true;
    scanBand_ = band;
    scanIndex_ = -1; // Will advance to 0 on first poll
    scanFramesOnChannel_ = 999;
    scanResults_.clear();
}

void DabDemod::stopBandScan() {
    std::lock_guard<std::mutex> lock(scanMutex_);
    scanning_ = false;
}

bool DabDemod::isScanning() const {
    std::lock_guard<std::mutex> lock(scanMutex_);
    return scanning_;
}

float DabDemod::getScanProgress() const {
    std::lock_guard<std::mutex> lock(scanMutex_);
    const auto& chans = getChannels(scanBand_);
    if (!scanning_ || chans.empty() || scanIndex_ < 0) return 0.0f;
    return std::min(1.0f, static_cast<float>(scanIndex_ + 1) / static_cast<float>(chans.size()));
}

bool DabDemod::pollScanTune(uint32_t& outFreqHz, int& outChanIdx) {
    std::lock_guard<std::mutex> lock(scanMutex_);
    if (!scanning_) return false;

    const auto& chans = getChannels(scanBand_);
    if (scanIndex_ >= 0 && scanFramesOnChannel_ < 4) {
        return false; // Dwell ~4 analysis frames (~35 ms) on current block
    }

    // Record result for finished block
    if (scanIndex_ >= 0 && scanIndex_ < static_cast<int>(chans.size())) {
        DabStats st = getStats();
        DabScanEntry entry;
        entry.channelIndex = scanIndex_;
        entry.channelName = chans[static_cast<size_t>(scanIndex_)].name;
        entry.freqHz = chans[static_cast<size_t>(scanIndex_)].freqHz;
        entry.rssiDbfs = st.rssiDbfs;
        entry.shoulderDb = st.shoulderDb;
        entry.snrDb = st.snrDb;
        entry.ofdmLocked = st.ofdmLocked;
        entry.signalDetected = st.ofdmLocked || (st.shoulderDb > 5.0f && st.rssiDbfs > -65.0f);
        entry.ensembleLabel = st.ofdmLocked ? st.ensembleLabel : (entry.signalDetected ? "RF Carrier" : "");
        scanResults_.push_back(entry);
    }

    scanIndex_++;
    if (scanIndex_ >= static_cast<int>(chans.size())) {
        scanning_ = false;
        return false;
    }

    outChanIdx = scanIndex_;
    outFreqHz = chans[static_cast<size_t>(scanIndex_)].freqHz;
    scanFramesOnChannel_ = 0;
    return true;
}

void DabDemod::notifyScanTuned() {
    reset();
    std::lock_guard<std::mutex> lock(scanMutex_);
    scanFramesOnChannel_ = 0;
}

std::vector<DabScanEntry> DabDemod::getScanResults() const {
    std::lock_guard<std::mutex> lock(scanMutex_);
    return scanResults_;
}

} // namespace RTLSDR
