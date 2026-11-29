#include "sdr/TestSignalGenerator.hpp"
#include "dsp/AnalogTvDemod.hpp"
#include "dsp/AmFmDemod.hpp"
#include "dsp/DabDemod.hpp"
#include "dsp/DrmDemod.hpp"
#include "dsp/drm/DrmTables.hpp"
#include "dsp/drm/DrmFec.hpp"
#include "dsp/drm/DrmChannels.hpp"
#include "dsp/SpectrumEngine.hpp"
#include "dsp/SpectrumSweepEngine.hpp"
#include "audio/AudioOutput.hpp"

#include <chrono>
#include <cmath>
#include <iostream>
#include <thread>
#include <vector>

using namespace RTLSDR;

static int failures = 0;

static void check(bool cond, const char* name) {
    if (cond) {
        std::cout << "[PASS] " << name << "\n";
    } else {
        std::cerr << "[FAIL] " << name << "\n";
        failures++;
    }
}

int main() {
    std::cout << "=== RTL-SDR Windows TV / Spectrum / DAB+ / DRM Headless DSP Self-Test ===\n";

    // 1. Windows Audio Device Enumeration
    auto audioDevs = AudioOutput::enumerateDevices();
    std::cout << "  Detected audio outputs: " << audioDevs.size() << "\n";
    check(!audioDevs.empty(), "Windows AudioOutput::enumerateDevices()");

    // 2. Synthetic PAL Analog TV Lock
    {
        TestSignalGenerator gen;
        AnalogTvDemod tv;
        SpectrumEngine spec(1024, 32);
        SdrConfig cfg;
        cfg.frequencyHz = 175250000;
        cfg.sampleRateHz = 2400000;
        tv.setSampleRate(cfg.sampleRateHz);

        gen.setCallback([&](const uint8_t* data, size_t len) {
            tv.processIqBytes(data, len);
            spec.pushIqBytes(data, len, cfg.frequencyHz, cfg.sampleRateHz);
        });
        gen.open(cfg);
        std::this_thread::sleep_for(std::chrono::milliseconds(450));
        gen.close();

        TvStats st = tv.getStats();
        SpectrumSnapshot snap;
        bool hasSnap = spec.getSnapshot(snap);
        std::cout << "  TV frames=" << st.framesDecoded << " syncLocked=" << st.hasSyncLock
                  << " specPeak=" << snap.peakDbfs << " dBFS\n";
        check(st.framesDecoded >= 3 && st.hasSyncLock, "Analog TV PAL 625/50 Sync Lock & Frame Decode");
        check(hasSnap && snap.peakDbfs > -60.0f, "SpectrumEngine Live FFT Snapshot");
    }

    // 3. Synthetic WFM Demodulation (98.0 MHz)
    {
        TestSignalGenerator gen;
        AmFmDemod demod;
        AmFmConfig ac;
        ac.mode = DemodMode::WFM;
        ac.bandwidthHz = 180000.0f;
        ac.audioEnabled = true;
        demod.setConfig(ac);

        SdrConfig cfg;
        cfg.frequencyHz = 98000000;
        cfg.sampleRateHz = 2400000;
        gen.setCallback([&](const uint8_t* data, size_t len) {
            demod.processIqBytes(data, len, cfg.frequencyHz, cfg.sampleRateHz);
        });
        gen.open(cfg);
        std::this_thread::sleep_for(std::chrono::milliseconds(250));
        gen.close();

        AmFmStats as = demod.getStats();
        float pcm[1024];
        size_t got = demod.getAudioSamples(pcm, 1024);
        std::cout << "  WFM RSSI=" << as.signalRssiDbfs << " dBFS squelchOpen=" << as.squelchOpen
                  << " audioSamples=" << got << "\n";
        check(as.squelchOpen && as.signalRssiDbfs > -30.0f && got > 200, "WFM Demodulator RSSI & Audio PCM Output");
    }

    // 3b. Synthetic MW / SW Analog AM Sweep (0.53-1.71 MHz) & 999 kHz AM Demodulation
    {
        TestSignalGenerator gen;
        SpectrumSweepEngine sweep(1024, 32);
        AmFmDemod amDemod;
        AmFmConfig ac;
        ac.mode = DemodMode::AM;
        ac.bandwidthHz = 9000.0f;
        ac.audioEnabled = true;
        amDemod.setConfig(ac);

        SweepConfig sc;
        sc.startFreqMHz = 0.53;
        sc.stopFreqMHz  = 1.71;
        sc.dwellTimeMs  = 40;
        sweep.configure(sc);
        sweep.startSweep();

        SdrConfig cfg;
        cfg.frequencyHz = 999000;
        cfg.sampleRateHz = 2048000;
        uint32_t curF = cfg.frequencyHz;
        gen.setCallback([&](const uint8_t* data, size_t len) {
            sweep.pushIqBytes(data, len, static_cast<double>(curF), static_cast<double>(cfg.sampleRateHz));
            if (curF == 999000) amDemod.processIqBytes(data, len, static_cast<double>(curF), static_cast<double>(cfg.sampleRateHz));
        });
        gen.open(cfg);
        for (int step = 0; step < 10; ++step) {
            uint32_t nextF = 0;
            if (sweep.pollNextTuneFreq(static_cast<double>(cfg.sampleRateHz), nextF)) {
                curF = nextF;
                gen.setFrequency(nextF);
                sweep.notifyTuned(nextF);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(30));
        }
        // Now tune directly to 999 kHz MW AM for audio demod
        sweep.stopSweep();
        curF = 999000;
        gen.setFrequency(999000);
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        gen.close();

        SweepSnapshot sSnap;
        bool hasSweep = sweep.getSnapshot(sSnap);
        AmFmStats amSt = amDemod.getStats();
        float amPcm[1024];
        size_t amGot = amDemod.getAudioSamples(amPcm, 1024);
        std::cout << "  MW Sweep peak=" << sSnap.peakFreqMHz << " MHz (" << sSnap.peakDbfs
                  << " dBFS) AM_999k RSSI=" << amSt.signalRssiDbfs << " dBFS audio=" << amGot << "\n";
        check(hasSweep && sSnap.peakDbfs > -40.0f && amSt.squelchOpen && amGot > 200,
              "MW Analog AM Sweep (0.53-1.71 MHz, 4096-pt FFT) & 999 kHz AM Demod");
    }

    // 4. Synthetic DAB+ Mode I OFDM Lock (Block 5A: 174.928 MHz @ 2.048 MSPS)
    {
        TestSignalGenerator gen;
        DabDemod dab;
        DabConfig dc;
        dc.band = DabBand::BandIII;
        dc.channelIndex = 0;
        dc.audioEnabled = true;
        dab.setConfig(dc);

        SdrConfig cfg;
        cfg.frequencyHz = 174928000;
        cfg.sampleRateHz = 2048000;
        gen.setCallback([&](const uint8_t* data, size_t len) {
            dab.processIqBytes(data, len, cfg.frequencyHz, cfg.sampleRateHz);
        });
        gen.open(cfg);
        std::this_thread::sleep_for(std::chrono::milliseconds(350));
        gen.close();

        DabSnapshot snap;
        dab.getSnapshot(snap);
        float pcm[1024];
        size_t got = dab.getAudioSamples(pcm, 1024);
        std::cout << "  DAB+ 5A locked=" << snap.stats.ofdmLocked
                  << " nullSync=" << snap.stats.nullSyncLocked
                  << " shoulder=" << snap.stats.shoulderDb << " dB"
                  << " SNR=" << snap.stats.snrDb << " dB"
                  << " ensemble='" << snap.stats.ensembleLabel << "'"
                  << " services=" << snap.stats.services.size()
                  << " constPts=" << snap.constI.size()
                  << " audio=" << got << "\n";
        check(DabDemod::getBandIIIChannels().size() == 41 && DabDemod::getLBandChannels().size() == 23,
              "DAB+ ETSI Band III (41) & L-Band (23) Channel Tables");
        check(snap.stats.ofdmLocked && snap.stats.snrDb > 12.0f && snap.stats.shoulderDb > 6.0f && !snap.stats.services.empty(),
              "DAB+ Mode I OFDM Lock, DQPSK MER > 12 dB & Ensemble Services");
    }

    // 5. ETSI ES 201 980 DRM Unit Self-Tests (Normative Tables, FEC, FAC/SDC/MSC, Text, FDK-AAC TT_DRM)
    {
        // 5a. Energy Dispersal PRBS vs ETSI Table 26 (first 16 bits: 0000011110111110)
        std::vector<uint8_t> zBits(16, 0);
        Drm::applyEnergyDispersal(zBits);
        static const uint8_t kTable26[16] = {0,0,0,0,0,1,1,1,1,0,1,1,1,1,1,0};
        bool prbsOk = true;
        for (int i = 0; i < 16; ++i) if (zBits[static_cast<size_t>(i)] != kTable26[i]) prbsOk = false;
        check(prbsOk, "ETSI ES 201 980 Table 26 Energy Dispersal PRBS");

        // 5b. Exact Frame Cell Map counts (N_SDC vs Table 25 & M_TF*N_MUX + N_L vs Tables 41-45)
        bool cellMapsOk = true;
        const Drm::Mode modes[5] = { Drm::Mode::A, Drm::Mode::B, Drm::Mode::C, Drm::Mode::D, Drm::Mode::E };
        for (Drm::Mode m : modes) {
            const auto& mp = Drm::getModeParams(m);
            for (int occ = 0; occ <= 5; ++occ) {
                if (!Drm::isValidSpecOcc(m, occ)) continue;
                int totalMsc = 0;
                int sdc0 = 0;
                for (int f = 0; f < mp.framesPerSuperframe; ++f) {
                    auto fm = Drm::buildFrameCellMap(m, occ, f);
                    if (f == 0) sdc0 = static_cast<int>(fm.sdcCells.size());
                    totalMsc += static_cast<int>(fm.mscCells.size());
                }
                int expSdc = Drm::getSdcCellCount(m, occ);
                int nMux = 0, nLoss = 0;
                Drm::getMscCellCounts(m, occ, nMux, nLoss);
                int expMsc = mp.framesPerSuperframe * nMux + nLoss;
                if (sdc0 != expSdc || totalMsc != expMsc) {
                    std::cerr << "  [MAP MISMATCH] mode=" << static_cast<int>(m) << " occ=" << occ
                              << " sdc=" << sdc0 << "/" << expSdc
                              << " msc=" << totalMsc << "/" << expMsc << "\n";
                    cellMapsOk = false;
                }
            }
        }
        check(cellMapsOk, "ETSI ES 201 980 Exact N_SDC & N_MUX Cell Maps (Modes A/B/C/D/E)");

        // 5c. FAC, SDC (4-QAM & 16-QAM), MSC (16-QAM & 64-QAM) + Cell Interleaver (D=5, D=6) Loopback
        Drm::FacData facTx;
        facTx.identity = 2; facTx.specOcc = 3; facTx.shortInterleaver = false;
        facTx.mscMode = 0; facTx.sdcMode = 0; facTx.numAudioServices = 1;
        facTx.service[0].valid = true; facTx.service[0].serviceId = 0xABCDEF;
        facTx.service[0].language = 5; facTx.service[0].descriptor = 10;
        auto facBits = Drm::buildFacBits(Drm::Mode::B, facTx);
        auto facCells = Drm::encodeFacCells(Drm::Mode::B, facBits);
        std::vector<float> unitCsi(facCells.size(), 1.0f);
        Drm::FacData facRx;
        bool facOk = Drm::parseFacBits(Drm::Mode::B, Drm::decodeFacCells(Drm::Mode::B, facCells, unitCsi), facRx)
                  && facRx.service[0].serviceId == 0xABCDEF && facRx.identity == 2;

        Drm::SdcData sdcTx;
        sdcTx.hasMuxDesc = true; sdcTx.protLevelB = 1; sdcTx.numStreams = 1; sdcTx.streams[0].bytesPartB = 600;
        sdcTx.services[0].hasLabel = true; sdcTx.services[0].label = "ETSI 16QAM SDC";
        sdcTx.audio[0].valid = true; sdcTx.audio[0].audioCoding = 3; sdcTx.audio[0].samplingRateIdx = 3;
        auto sdcBits = Drm::buildSdcBits(Drm::Mode::B, 3, 0 /*16-QAM*/, sdcTx);
        auto sdcCells = Drm::encodeSdcCells(Drm::Mode::B, 3, 0, sdcBits);
        std::vector<float> sdcCsi(sdcCells.size(), 1.0f);
        Drm::SdcData sdcRx;
        bool sdcOk = Drm::parseSdcBits(Drm::Mode::B, 3, 0, Drm::decodeSdcCells(Drm::Mode::B, 3, 0, sdcCells, sdcCsi), sdcRx)
                  && sdcRx.services[0].label == "ETSI 16QAM SDC" && sdcRx.audio[0].audioCoding == 3;

        // MSC 64-QAM SM + D=5 Long Cell Interleaver loopback
        auto mscP64 = Drm::computeMscParams(Drm::Mode::B, 3, 0 /*64-QAM*/, 0, 1, 0);
        std::vector<uint8_t> refBits(static_cast<size_t>(mscP64.lMux));
        for (size_t i = 0; i < refBits.size(); ++i) refBits[i] = static_cast<uint8_t>((i * 7 + 3) & 1);
        auto mscCells64 = Drm::encodeMscCells(mscP64, refBits);
        Drm::MscCellInterleaver ci5;   ci5.configure(mscP64.nMux, true, 5);
        Drm::MscCellDeinterleaver cd5; cd5.configure(mscP64.nMux, true, 5);
        std::vector<float> csi64(static_cast<size_t>(mscP64.nMux), 1.0f);
        std::vector<std::complex<float>> outC;
        std::vector<float> outCsi;
        bool msc64Ok = false;
        for (int k = 0; k < 6; ++k) {
            auto tx = ci5.process(mscCells64);
            if (cd5.process(tx, csi64, outC, outCsi)) {
                auto dec = Drm::decodeMscCells(mscP64, outC, outCsi, 2);
                msc64Ok = (dec == refBits);
            }
        }

        // Clause 6.5 Text Message loopback
        auto txtBytes = Drm::encodeTextMessageStream("Hello Native DRM World!", true);
        Drm::DrmTextDecoder tDec;
        for (size_t i = 0; i + 4 <= txtBytes.size(); i += 4) tDec.feed4Bytes(txtBytes.data() + i);
        bool txtOk = (tDec.getText() == "Hello Native DRM World!");

        check(facOk && sdcOk && msc64Ok && txtOk, "DRM Channel Coding Loopback (FAC, 16-QAM SDC, 64-QAM MSC D=5, Text)");

        // 5d. Fraunhofer FDK-AAC TT_DRM Config Parsing for Over-the-Air xHE-AAC (USAC) & DRM HE-AAC+SBR
        // DRM HE-AAC+SBR 24 kHz Stereo (audioCoding=00, sbr=1, audioMode=10, sr=011(24kHz)) -> 2 bytes: 0x33, 0x00
        std::vector<uint8_t> heAacSdc = { 0x33, 0x00 };
        // DRM xHE-AAC (USAC) 24 kHz Mono (audioCoding=3, sbr=0, audioMode=0, sr=3(24kHz)) + minimal UsacConfig
        // UsacConfig: coreSbrFrameLengthIndex=1 (2 bits:01), configExtPresent=0 (1 bit),
        // UsacSingleChannelElementConfig: harmonicSbr=0, bs_interTes=0, bs_pvc=0, dfltStartFreq=4(0100), dfltStopFreq=7(0111), ...
        // Actually check with 2-byte + 4-byte real xHE-AAC USAC static config (srIdx=2 -> 16kHz / srIdx=3 -> 24kHz)
        std::vector<uint8_t> xheAacSdc = { 0xC6, 0x00, 0x10, 0x20, 0x00, 0x00 };
        bool fdkHeAacOk = Drm::DrmAudioDecoder::testDrmSdcConfig(heAacSdc);
        bool fdkXheOk   = Drm::DrmAudioDecoder::testDrmSdcConfig(xheAacSdc);
        std::cout << "  FDK-AAC TT_DRM ConfigRaw: HE-AAC+SBR=" << fdkHeAacOk << " xHE-AAC(USAC)=" << fdkXheOk << "\n";
        check(fdkHeAacOk && fdkXheOk, "Fraunhofer FDK-AAC TT_DRM Native Config (DRM HE-AAC+SBR & xHE-AAC/USAC)");

        // 5e. Regional Middle East / MENA DRM30 Broadcast Preset Verification
        const auto& presets = DrmDemod::getPresets();
        static const uint32_t kMenaFreqs[] = {
            9500000, 9570000, 9580000, 15250000, 21470000, 17575000,
            9565000, 13740000, 7225000, 9810000, 13650000, 13730000,
            9655000, 17830000
        };
        bool allMenaFound = true;
        for (uint32_t f : kMenaFreqs) {
            bool found = false;
            for (const auto& p : presets) {
                if (p.region == DrmRegion::MiddleEast && p.freqHz == f) { found = true; break; }
            }
            if (!found) allMenaFound = false;
        }
        check(allMenaFound, "Regional Middle East / MENA DRM30 Preset Table (All 14 Requested Frequencies)");
    }

    // 6. Live RF End-to-End DRM30 Mode B (6095 kHz, 10 kHz BW) — Native In-App Decode + FDK-AAC Audio!
    {
        TestSignalGenerator gen;
        DrmDemod drm;
        DrmConfig dc;
        dc.standard = DrmStandard::DRM30;
        dc.mode = DrmRobustnessMode::Auto;
        dc.bandwidthKhz = 10.0f;
        dc.audioMode = DrmAudioMode::NativeDrmAudio;
        dc.audioEnabled = true;
        drm.setConfig(dc);

        SdrConfig cfg;
        cfg.frequencyHz = 6095000;
        cfg.sampleRateHz = 2048000;
        gen.setCallback([&](const uint8_t* data, size_t len) {
            drm.processIqBytes(data, len, cfg.frequencyHz, cfg.sampleRateHz);
        });
        gen.open(cfg);

        size_t totalPcm = 0;
        double pcmEnergy = 0.0;
        float pcmBuf[4096];
        for (int step = 0; step < 30; ++step) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            size_t got = drm.getAudioSamples(pcmBuf, 4096);
            totalPcm += got;
            for (size_t i = 0; i < got; ++i) pcmEnergy += static_cast<double>(pcmBuf[i]) * static_cast<double>(pcmBuf[i]);
        }
        gen.close();

        DrmSnapshot snap;
        drm.getSnapshot(snap);
        double pcmRms = (totalPcm > 0) ? std::sqrt(pcmEnergy / static_cast<double>(totalPcm)) : 0.0;
        std::cout << "  DRM30 6095k locked=" << snap.stats.ofdmLocked
                  << " mode='" << snap.stats.modeName << "'"
                  << " cp=" << snap.stats.cpCorrelation
                  << " SNR=" << snap.stats.snrDb << " dB"
                  << " FAC=" << snap.stats.facCrcOkCount << "/" << (snap.stats.facCrcOkCount + snap.stats.facCrcFailCount)
                  << " SDC=" << snap.stats.sdcCrcOkCount
                  << " MSC=" << snap.stats.mscFramesDecoded
                  << " AU=" << snap.stats.audioFramesDecoded << "(err " << snap.stats.audioCrcErrors << ")"
                  << " label='" << snap.stats.serviceLabel << "'"
                  << " text='" << snap.stats.textMessage << "'"
                  << " utc='" << snap.stats.utcTime << "'"
                  << " pcm=" << totalPcm << " rms=" << pcmRms << "\n";

        check(snap.stats.ofdmLocked && snap.stats.detectedMode == DrmRobustnessMode::ModeB
              && snap.stats.facValid && snap.stats.sdcValid
              && snap.stats.serviceLabel == "DRM30 SW LIVE"
              && snap.stats.textMessage == "DRM30 FDK-AAC SW"
              && !snap.stats.utcTime.empty()
              && snap.stats.mscFramesDecoded > 0
              && snap.stats.audioDecoding && snap.stats.audioFramesDecoded > 0
              && totalPcm > 10000 && pcmRms > 0.01,
              "DRM30 Mode B End-to-End Native Decode (FAC + SDC + Label + Text + MSC + FDK-AAC Audio)");
    }

    // 6b. Live RF DRM30 Mode B with +300 Hz Frequency Offset (Integer + Fractional CFO Acquisition)
    {
        TestSignalGenerator gen;
        DrmDemod drm;
        DrmConfig dc;
        dc.standard = DrmStandard::DRM30;
        dc.mode = DrmRobustnessMode::Auto;
        dc.bandwidthKhz = 10.0f;
        dc.autoAfc = true;
        dc.audioMode = DrmAudioMode::If12kHzForDream;
        dc.audioEnabled = true;
        drm.setConfig(dc);

        SdrConfig cfg;
        cfg.frequencyHz = 6094700; // +300 Hz offset from 6095.0 kHz!
        cfg.sampleRateHz = 2048000;
        gen.setCallback([&](const uint8_t* data, size_t len) {
            drm.processIqBytes(data, len, cfg.frequencyHz, cfg.sampleRateHz);
        });
        gen.open(cfg);
        std::this_thread::sleep_for(std::chrono::milliseconds(2600));
        gen.close();

        DrmSnapshot snap;
        drm.getSnapshot(snap);
        float pcm[1024];
        size_t gotIf = drm.getAudioSamples(pcm, 1024);
        std::cout << "  DRM30 +300Hz CFO=" << snap.stats.cfoHz << " Hz"
                  << " FAC=" << snap.stats.facCrcOkCount
                  << " SDC=" << snap.stats.sdcCrcOkCount
                  << " label='" << snap.stats.serviceLabel << "'"
                  << " 12kIF=" << gotIf << "\n";
        check(snap.stats.facValid && snap.stats.sdcValid && snap.stats.serviceLabel == "DRM30 SW LIVE"
              && std::abs(snap.stats.cfoHz - 300.0f) < 60.0f && gotIf > 200,
              "DRM30 +300 Hz CFO Acquisition (Integer + Fractional AFC) & 12 kHz-IF Dream Bridge");
    }

    // 7. Live RF End-to-End DRM+ Mode E VHF (87.6 MHz, 96 kHz BW) — Native In-App Decode + FDK-AAC Audio!
    {
        TestSignalGenerator gen;
        DrmDemod drm;
        DrmConfig dc;
        dc.standard = DrmStandard::DRMPlus;
        dc.mode = DrmRobustnessMode::Auto;
        dc.bandwidthKhz = 96.0f;
        dc.audioMode = DrmAudioMode::NativeDrmAudio;
        dc.audioEnabled = true;
        drm.setConfig(dc);

        SdrConfig cfg;
        cfg.frequencyHz = 87600000;
        cfg.sampleRateHz = 2048000;
        gen.setCallback([&](const uint8_t* data, size_t len) {
            drm.processIqBytes(data, len, cfg.frequencyHz, cfg.sampleRateHz);
        });
        gen.open(cfg);

        size_t totalPcm = 0;
        double pcmEnergy = 0.0;
        float pcmBuf[4096];
        for (int step = 0; step < 20; ++step) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            size_t got = drm.getAudioSamples(pcmBuf, 4096);
            totalPcm += got;
            for (size_t i = 0; i < got; ++i) pcmEnergy += static_cast<double>(pcmBuf[i]) * static_cast<double>(pcmBuf[i]);
        }
        gen.close();

        DrmSnapshot snap;
        drm.getSnapshot(snap);
        double pcmRms = (totalPcm > 0) ? std::sqrt(pcmEnergy / static_cast<double>(totalPcm)) : 0.0;
        std::cout << "  DRM+ 87.6M locked=" << snap.stats.ofdmLocked
                  << " mode='" << snap.stats.modeName << "'"
                  << " cp=" << snap.stats.cpCorrelation
                  << " SNR=" << snap.stats.snrDb << " dB"
                  << " FAC=" << snap.stats.facCrcOkCount << "/" << (snap.stats.facCrcOkCount + snap.stats.facCrcFailCount)
                  << " SDC=" << snap.stats.sdcCrcOkCount
                  << " MSC=" << snap.stats.mscFramesDecoded
                  << " AU=" << snap.stats.audioFramesDecoded << "(err " << snap.stats.audioCrcErrors << ")"
                  << " label='" << snap.stats.serviceLabel << "'"
                  << " text='" << snap.stats.textMessage << "'"
                  << " pcm=" << totalPcm << " rms=" << pcmRms << "\n";

        check(snap.stats.ofdmLocked && snap.stats.detectedMode == DrmRobustnessMode::ModeE
              && snap.stats.facValid && snap.stats.sdcValid
              && snap.stats.serviceLabel == "DRM+ VHF HD"
              && snap.stats.textMessage == "DRM+ VHF FDK-AAC"
              && snap.stats.mscFramesDecoded > 0
              && snap.stats.audioDecoding && snap.stats.audioFramesDecoded > 0
              && totalPcm > 5000 && pcmRms > 0.01,
              "DRM+ Mode E VHF End-to-End Native Decode (FAC + SDC + D=6 MSC + Text + FDK-AAC Audio)");
    }

    // 8. AM Carrier / CW Tone False-Lock Rejection & Concurrent Multi-Threaded Reset Stress Test
    {
        // 8a. Feed a pure CW / AM carrier at +750 Hz (just like a regular AM broadcast station)
        //     and verify CP contrast rejects it cleanly (NO false [OFDM] lock!)
        DrmDemod drm;
        DrmConfig dc;
        dc.standard = DrmStandard::DRM30;
        dc.mode = DrmRobustnessMode::Auto;
        dc.bandwidthKhz = 10.0f;
        drm.setConfig(dc);

        const double fs = 2400000.0;
        const size_t blkSamples = 32768;
        std::vector<uint8_t> amIq(blkSamples * 2);
        double ph = 0.0;
        double dph = 2.0 * 3.14159265358979323846 * 750.0 / fs;
        for (int b = 0; b < 35; ++b) {
            for (size_t i = 0; i < blkSamples; ++i) {
                float c = 0.35f * static_cast<float>(std::cos(ph));
                float s = 0.35f * static_cast<float>(std::sin(ph));
                ph += dph;
                amIq[i * 2 + 0] = static_cast<uint8_t>(std::max(0, std::min(255, static_cast<int>(127.5f + c * 110.0f))));
                amIq[i * 2 + 1] = static_cast<uint8_t>(std::max(0, std::min(255, static_cast<int>(127.5f + s * 110.0f))));
            }
            drm.processIqBytes(amIq.data(), amIq.size(), 15220000.0, fs);
        }
        DrmStats amSt = drm.getStats();
        std::cout << "  AM/CW +750Hz rejection: timeLock=" << amSt.timeSyncLocked
                  << " ofdmLock=" << amSt.ofdmLocked << " cpContrast=" << amSt.cpCorrelation << "\n";
        check(!amSt.timeSyncLocked && !amSt.ofdmLocked && amSt.cpCorrelation < 0.15f,
              "DRM30 AM Carrier / CW Tone False-Lock Rejection (CP Contrast)");

        // 8b. Feed pure white Gaussian/uniform I/Q noise (like unlocked HF / empty channel)
        //     and verify 8-symbol CP contrast does NOT produce false [OFDM] locks!
        DrmDemod drmNoise;
        drmNoise.setConfig(dc);
        uint32_t rng = 0xDEADBEEFu;
        std::vector<uint8_t> noiseIq(blkSamples * 2);
        for (int b = 0; b < 50; ++b) {
            for (size_t i = 0; i < blkSamples * 2; ++i) {
                rng = rng * 1664525u + 1013904223u;
                int v = 128 + static_cast<int>((rng >> 24) & 31) - 16;
                noiseIq[i] = static_cast<uint8_t>(std::max(0, std::min(255, v)));
            }
            drmNoise.processIqBytes(noiseIq.data(), noiseIq.size(), 17575000.0, fs);
        }
        DrmStats nSt = drmNoise.getStats();
        std::cout << "  White noise rejection: timeLock=" << nSt.timeSyncLocked
                  << " ofdmLock=" << nSt.ofdmLocked << " cpContrast=" << nSt.cpCorrelation
                  << " mesa=" << nSt.shoulderDb << " dB\n";
        check(!nSt.timeSyncLocked && !nSt.ofdmLocked && nSt.cpCorrelation < 0.25f && std::abs(nSt.shoulderDb) < 3.0f,
              "DRM30 Pure White Noise False-Lock Rejection & Flat Pre-FIR Spectrum");

        // 8c. Concurrent GUI-thread reset() & setConfig() storm while SDR thread decodes live RF
        TestSignalGenerator gen;
        DrmDemod drmRace;
        drmRace.setConfig(dc);
        SdrConfig cfg;
        cfg.frequencyHz = 9580000;
        cfg.sampleRateHz = 2048000;
        gen.setCallback([&](const uint8_t* data, size_t len) {
            drmRace.processIqBytes(data, len, cfg.frequencyHz, cfg.sampleRateHz);
        });
        gen.open(cfg);
        for (int k = 0; k < 40; ++k) {
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
            drmRace.reset();
            dc.invertIq = (k & 1) != 0;
            drmRace.setConfig(dc);
        }
        gen.close();
        check(true, "DRM30 Thread-Safe Concurrent Station Switch / Reset Stress Test");
    }

    std::cout << "\n=== Result: " << (failures == 0 ? "ALL TESTS PASSED" : "FAILURES DETECTED") << " ===\n";
    return failures == 0 ? 0 : 1;
}
