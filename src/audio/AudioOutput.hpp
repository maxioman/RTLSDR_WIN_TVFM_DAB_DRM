#pragma once

#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

namespace RTLSDR {

struct AudioDeviceInfo {
    int id = -1; // -1 = system default (WAVE_MAPPER on Windows)
    std::string name;
};

class AudioOutput {
public:
    AudioOutput();
    ~AudioOutput();

    // Enumerate available audio playback devices (supports routing to VB-Cable for Dream DRM)
    static std::vector<AudioDeviceInfo> enumerateDevices();

    bool open(uint32_t sampleRate = 48000, int deviceId = -1);
    void close();
    bool isOpen() const { return isOpen_; }
    int currentDeviceId() const { return deviceId_; }

    // Push mono float PCM samples in [-1.0, 1.0]
    void pushSamples(const float* samples, size_t count);
    void clear();

private:
    size_t popSamples(float* dest, size_t maxCount);

    bool isOpen_ = false;
    uint32_t sampleRate_ = 48000;
    int deviceId_ = -1;

    std::vector<float> ringBuffer_;
    size_t writeIdx_ = 0;
    size_t readIdx_ = 0;
    mutable std::mutex mutex_;

    struct Impl;
    Impl* impl_ = nullptr;
};

} // namespace RTLSDR
