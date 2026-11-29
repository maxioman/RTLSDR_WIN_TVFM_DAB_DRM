#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace RTLSDR {

enum class SdrSourceType {
    RtlTcpNetwork = 0,
    LocalRtlUsb   = 1,
    TestGenerator = 2
};

struct SdrConfig {
    SdrSourceType sourceType = SdrSourceType::TestGenerator;
    std::string remoteHost = "127.0.0.1";
    uint16_t remotePort = 1234;
    uint32_t deviceIndex = 0;         // Local USB device index
    uint32_t frequencyHz = 175250000; // Default: VHF CH E5 PAL Video Carrier (175.25 MHz)
    uint32_t sampleRateHz = 2400000;  // 2.4 MSPS (2.048 MSPS optimal for DAB+)
    int tunerGainTenthsDb = 250;      // 25.0 dB
    bool tunerAgc = false;
    bool rtlAgc = false;
    int frequencyCorrectionPpm = 0;
    int directSampling = 0;           // 0: Off, 1: I-ADC, 2: Q-ADC (for HF/DRM30)
    int64_t upconverterOffsetHz = 0;  // e.g., +125000000 Hz for Ham It Up, +120000000 Hz for SpyVerter
    bool biasTee = false;
};

struct SdrStats {
    bool connected = false;
    std::string deviceName = "RTL-SDR (Disconnected)";
    std::string tunerType = "Unknown";
    uint64_t bytesReceived = 0;
    float currentKBytesPerSec = 0.0f;
    uint32_t bufferOverruns = 0;
    uint32_t droppedPackets = 0;
};

} // namespace RTLSDR
