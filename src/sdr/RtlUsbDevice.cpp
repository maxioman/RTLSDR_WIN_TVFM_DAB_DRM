#include "RtlUsbDevice.hpp"
#include <iostream>
#include <cstring>
#include <chrono>

#if defined(HAVE_LIBRTLSDR)
#include <rtl-sdr.h>
#elif defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace RTLSDR {

#if !defined(HAVE_LIBRTLSDR) && defined(_WIN32)
namespace {

using rtlsdr_read_async_cb_t = void(*)(unsigned char* buf, uint32_t len, void* ctx);

struct RtlDllApi {
    HMODULE mod = nullptr;
    bool attempted = false;
    std::string loadedName;

    uint32_t (*get_device_count)() = nullptr;
    int (*get_device_usb_strings)(uint32_t, char*, char*, char*) = nullptr;
    const char* (*get_device_name)(uint32_t) = nullptr;
    int (*open)(rtlsdr_dev**, uint32_t) = nullptr;
    int (*close)(rtlsdr_dev*) = nullptr;
    int (*set_sample_rate)(rtlsdr_dev*, uint32_t) = nullptr;
    int (*set_center_freq)(rtlsdr_dev*, uint32_t) = nullptr;
    int (*set_tuner_gain_mode)(rtlsdr_dev*, int) = nullptr;
    int (*set_tuner_gain)(rtlsdr_dev*, int) = nullptr;
    int (*set_agc_mode)(rtlsdr_dev*, int) = nullptr;
    int (*set_freq_correction)(rtlsdr_dev*, int) = nullptr;
    int (*set_direct_sampling)(rtlsdr_dev*, int) = nullptr;
    int (*set_bias_tee)(rtlsdr_dev*, int) = nullptr;
    int (*reset_buffer)(rtlsdr_dev*) = nullptr;
    int (*read_async)(rtlsdr_dev*, rtlsdr_read_async_cb_t, void*, uint32_t, uint32_t) = nullptr;
    int (*cancel_async)(rtlsdr_dev*) = nullptr;
    int (*get_tuner_type)(rtlsdr_dev*) = nullptr;

    bool load() {
        if (mod) return true;
        if (attempted) return false;
        attempted = true;

        const char* candidates[] = { "rtlsdr.dll", "librtlsdr.dll" };
        for (const char* name : candidates) {
            mod = LoadLibraryA(name);
            if (mod) {
                loadedName = name;
                break;
            }
        }
        if (!mod) return false;

        auto sym = [this](const char* s) -> FARPROC { return GetProcAddress(mod, s); };
        get_device_count       = reinterpret_cast<decltype(get_device_count)>(sym("rtlsdr_get_device_count"));
        get_device_usb_strings = reinterpret_cast<decltype(get_device_usb_strings)>(sym("rtlsdr_get_device_usb_strings"));
        get_device_name        = reinterpret_cast<decltype(get_device_name)>(sym("rtlsdr_get_device_name"));
        open                   = reinterpret_cast<decltype(open)>(sym("rtlsdr_open"));
        close                  = reinterpret_cast<decltype(close)>(sym("rtlsdr_close"));
        set_sample_rate        = reinterpret_cast<decltype(set_sample_rate)>(sym("rtlsdr_set_sample_rate"));
        set_center_freq        = reinterpret_cast<decltype(set_center_freq)>(sym("rtlsdr_set_center_freq"));
        set_tuner_gain_mode    = reinterpret_cast<decltype(set_tuner_gain_mode)>(sym("rtlsdr_set_tuner_gain_mode"));
        set_tuner_gain         = reinterpret_cast<decltype(set_tuner_gain)>(sym("rtlsdr_set_tuner_gain"));
        set_agc_mode           = reinterpret_cast<decltype(set_agc_mode)>(sym("rtlsdr_set_agc_mode"));
        set_freq_correction    = reinterpret_cast<decltype(set_freq_correction)>(sym("rtlsdr_set_freq_correction"));
        set_direct_sampling    = reinterpret_cast<decltype(set_direct_sampling)>(sym("rtlsdr_set_direct_sampling"));
        set_bias_tee           = reinterpret_cast<decltype(set_bias_tee)>(sym("rtlsdr_set_bias_tee"));
        reset_buffer           = reinterpret_cast<decltype(reset_buffer)>(sym("rtlsdr_reset_buffer"));
        read_async             = reinterpret_cast<decltype(read_async)>(sym("rtlsdr_read_async"));
        cancel_async           = reinterpret_cast<decltype(cancel_async)>(sym("rtlsdr_cancel_async"));
        get_tuner_type         = reinterpret_cast<decltype(get_tuner_type)>(sym("rtlsdr_get_tuner_type"));

        if (!get_device_count || !open || !close || !set_sample_rate || !set_center_freq ||
            !reset_buffer || !read_async || !cancel_async) {
            FreeLibrary(mod);
            mod = nullptr;
            return false;
        }
        return true;
    }
};

static RtlDllApi& rtlApi() {
    static RtlDllApi api;
    api.load();
    return api;
}

static const char* tunerEnumToString(int t) {
    switch (t) {
        case 1: return "Elonics E4000";
        case 2: return "Fitipower FC0012";
        case 3: return "Fitipower FC0013";
        case 4: return "FCI FC2580";
        case 5: return "Rafael Micro R820T";
        case 6: return "Rafael Micro R828D";
        default: return "RTL2832U USB Tuner";
    }
}

} // namespace
#endif

bool RtlUsbDevice::isDriverAvailable() {
#if defined(HAVE_LIBRTLSDR)
    return true;
#elif defined(_WIN32)
    return rtlApi().mod != nullptr;
#else
    return false;
#endif
}

std::string RtlUsbDevice::getDriverStatus() {
#if defined(HAVE_LIBRTLSDR)
    return "Compiled with native librtlsdr";
#elif defined(_WIN32)
    auto& api = rtlApi();
    if (api.mod) {
        uint32_t count = api.get_device_count ? api.get_device_count() : 0;
        return "Loaded " + api.loadedName + " (" + std::to_string(count) + " USB dongle(s) detected)";
    }
    return "rtlsdr.dll not found next to executable (place Osmocom rtlsdr.dll + libusb-1.0.dll alongside .exe)";
#else
    return "Built without librtlsdr";
#endif
}

std::vector<std::string> RtlUsbDevice::listDevices() {
    std::vector<std::string> out;
#if defined(HAVE_LIBRTLSDR)
    uint32_t count = rtlsdr_get_device_count();
    for (uint32_t i = 0; i < count; ++i) {
        char v[256] = {}, p[256] = {}, s[256] = {};
        rtlsdr_get_device_usb_strings(i, v, p, s);
        out.push_back("#" + std::to_string(i) + ": " + std::string(p) + " (SN: " + s + ")");
    }
#elif defined(_WIN32)
    auto& api = rtlApi();
    if (api.mod && api.get_device_count) {
        uint32_t count = api.get_device_count();
        for (uint32_t i = 0; i < count; ++i) {
            char v[256] = {}, p[256] = {}, s[256] = {};
            if (api.get_device_usb_strings) {
                api.get_device_usb_strings(i, v, p, s);
            }
            const char* name = api.get_device_name ? api.get_device_name(i) : "RTL-SDR";
            out.push_back("#" + std::to_string(i) + ": " + std::string(p[0] ? p : name) + " (SN: " + s + ")");
        }
    }
#endif
    return out;
}

RtlUsbDevice::RtlUsbDevice() = default;

RtlUsbDevice::~RtlUsbDevice() {
    close();
}

void RtlUsbDevice::rtlsdrAsyncCallback(unsigned char* buf, uint32_t len, void* ctx) {
    auto* self = static_cast<RtlUsbDevice*>(ctx);
    if (!self || !self->isRunning_) return;

    if (self->callback_) {
        self->callback_(buf, len);
    }

    std::lock_guard<std::mutex> lock(self->statsMutex_);
    self->stats_.bytesReceived += len;
}

bool RtlUsbDevice::open(const SdrConfig& config) {
    close();
    config_ = config;

    int64_t hwFreq = static_cast<int64_t>(config.frequencyHz) + config.upconverterOffsetHz;
    if (hwFreq < 0) hwFreq = 0;

#if defined(HAVE_LIBRTLSDR)
    uint32_t deviceCount = rtlsdr_get_device_count();
    if (deviceCount == 0) {
        std::cerr << "[RtlUsbDevice] No RTL-SDR USB devices found on host.\n";
        return false;
    }

    uint32_t idx = (config.deviceIndex < deviceCount) ? config.deviceIndex : 0;
    char vendor[256] = {}, product[256] = {}, serial[256] = {};
    rtlsdr_get_device_usb_strings(idx, vendor, product, serial);
    std::cout << "[RtlUsbDevice] Found: " << vendor << " " << product << " (SN: " << serial << ")\n";

    if (rtlsdr_open(&dev_, idx) < 0) {
        std::cerr << "[RtlUsbDevice] Failed to open RTL-SDR device\n";
        return false;
    }

    rtlsdr_set_direct_sampling(dev_, config.directSampling);
    rtlsdr_set_sample_rate(dev_, config.sampleRateHz);
    rtlsdr_set_center_freq(dev_, static_cast<uint32_t>(hwFreq));

    if (config.tunerAgc) {
        rtlsdr_set_tuner_gain_mode(dev_, 0);
    } else {
        rtlsdr_set_tuner_gain_mode(dev_, 1);
        rtlsdr_set_tuner_gain(dev_, config.tunerGainTenthsDb);
    }

    rtlsdr_set_agc_mode(dev_, config.rtlAgc ? 1 : 0);
    rtlsdr_set_freq_correction(dev_, config.frequencyCorrectionPpm);
    rtlsdr_reset_buffer(dev_);

    {
        std::lock_guard<std::mutex> lock(statsMutex_);
        stats_.connected = true;
        stats_.deviceName = std::string(product) + " (" + serial + ")";
        stats_.tunerType = "Local USB R820T/RTL2832U";
        stats_.bytesReceived = 0;
        stats_.currentKBytesPerSec = static_cast<float>(config.sampleRateHz * 2) / 1024.0f;
    }

    shouldStop_ = false;
    isRunning_ = true;
    workerThread_ = std::thread(&RtlUsbDevice::asyncReadLoop, this);
    return true;

#elif defined(_WIN32)
    auto& api = rtlApi();
    if (!api.mod) {
        std::cerr << "[RtlUsbDevice] rtlsdr.dll not found. Place Osmocom rtlsdr.dll + libusb-1.0.dll next to the .exe, or use rtl_tcp.\n";
        return false;
    }

    uint32_t deviceCount = api.get_device_count();
    if (deviceCount == 0) {
        std::cerr << "[RtlUsbDevice] No RTL-SDR USB dongles found (verify Zadig WinUSB driver is installed).\n";
        return false;
    }

    uint32_t idx = (config.deviceIndex < deviceCount) ? config.deviceIndex : 0;
    char vendor[256] = {}, product[256] = {}, serial[256] = {};
    if (api.get_device_usb_strings) {
        api.get_device_usb_strings(idx, vendor, product, serial);
    }

    if (api.open(&dev_, idx) < 0 || !dev_) {
        std::cerr << "[RtlUsbDevice] Failed to open RTL-SDR USB device #" << idx << "\n";
        return false;
    }

    if (api.set_direct_sampling) api.set_direct_sampling(dev_, config.directSampling);
    api.set_sample_rate(dev_, config.sampleRateHz);
    api.set_center_freq(dev_, static_cast<uint32_t>(hwFreq));

    if (api.set_tuner_gain_mode) {
        if (config.tunerAgc) {
            api.set_tuner_gain_mode(dev_, 0);
        } else {
            api.set_tuner_gain_mode(dev_, 1);
            if (api.set_tuner_gain) api.set_tuner_gain(dev_, config.tunerGainTenthsDb);
        }
    }
    if (api.set_agc_mode) api.set_agc_mode(dev_, config.rtlAgc ? 1 : 0);
    if (api.set_freq_correction) api.set_freq_correction(dev_, config.frequencyCorrectionPpm);
    if (api.set_bias_tee && config.biasTee) api.set_bias_tee(dev_, 1);
    api.reset_buffer(dev_);

    int tunerId = api.get_tuner_type ? api.get_tuner_type(dev_) : 0;

    {
        std::lock_guard<std::mutex> lock(statsMutex_);
        stats_.connected = true;
        stats_.deviceName = std::string(product[0] ? product : "RTL-SDR USB") + " (SN: " + serial + ")";
        stats_.tunerType = tunerEnumToString(tunerId);
        stats_.bytesReceived = 0;
        stats_.currentKBytesPerSec = static_cast<float>(config.sampleRateHz * 2) / 1024.0f;
    }

    shouldStop_ = false;
    isRunning_ = true;
    workerThread_ = std::thread(&RtlUsbDevice::asyncReadLoop, this);
    return true;
#else
    std::cerr << "[RtlUsbDevice] Built without librtlsdr support.\n";
    return false;
#endif
}

void RtlUsbDevice::close() {
    shouldStop_ = true;
#if defined(HAVE_LIBRTLSDR)
    if (dev_) rtlsdr_cancel_async(dev_);
#elif defined(_WIN32)
    if (dev_ && rtlApi().cancel_async) rtlApi().cancel_async(dev_);
#endif
    if (workerThread_.joinable()) {
        workerThread_.join();
    }
#if defined(HAVE_LIBRTLSDR)
    if (dev_) {
        rtlsdr_close(dev_);
        dev_ = nullptr;
    }
#elif defined(_WIN32)
    if (dev_ && rtlApi().close) {
        rtlApi().close(dev_);
        dev_ = nullptr;
    }
#endif
    isRunning_ = false;

    std::lock_guard<std::mutex> lock(statsMutex_);
    stats_.connected = false;
    stats_.currentKBytesPerSec = 0.0f;
}

void RtlUsbDevice::setFrequency(uint32_t frequencyHz) {
    config_.frequencyHz = frequencyHz;
    int64_t hwFreq = static_cast<int64_t>(frequencyHz) + config_.upconverterOffsetHz;
    if (hwFreq < 0) hwFreq = 0;
#if defined(HAVE_LIBRTLSDR)
    if (dev_) rtlsdr_set_center_freq(dev_, static_cast<uint32_t>(hwFreq));
#elif defined(_WIN32)
    if (dev_ && rtlApi().set_center_freq) rtlApi().set_center_freq(dev_, static_cast<uint32_t>(hwFreq));
#endif
}

void RtlUsbDevice::setSampleRate(uint32_t sampleRateHz) {
    config_.sampleRateHz = sampleRateHz;
#if defined(HAVE_LIBRTLSDR)
    if (dev_) rtlsdr_set_sample_rate(dev_, sampleRateHz);
#elif defined(_WIN32)
    if (dev_ && rtlApi().set_sample_rate) rtlApi().set_sample_rate(dev_, sampleRateHz);
#endif
}

void RtlUsbDevice::setGain(int gainTenthsDb) {
    config_.tunerGainTenthsDb = gainTenthsDb;
    config_.tunerAgc = false;
#if defined(HAVE_LIBRTLSDR)
    if (dev_) {
        rtlsdr_set_tuner_gain_mode(dev_, 1);
        rtlsdr_set_tuner_gain(dev_, gainTenthsDb);
    }
#elif defined(_WIN32)
    if (dev_) {
        if (rtlApi().set_tuner_gain_mode) rtlApi().set_tuner_gain_mode(dev_, 1);
        if (rtlApi().set_tuner_gain) rtlApi().set_tuner_gain(dev_, gainTenthsDb);
    }
#endif
}

void RtlUsbDevice::setTunerAgc(bool enable) {
    config_.tunerAgc = enable;
#if defined(HAVE_LIBRTLSDR)
    if (dev_) rtlsdr_set_tuner_gain_mode(dev_, enable ? 0 : 1);
#elif defined(_WIN32)
    if (dev_ && rtlApi().set_tuner_gain_mode) rtlApi().set_tuner_gain_mode(dev_, enable ? 0 : 1);
#endif
}

void RtlUsbDevice::setRtlAgc(bool enable) {
    config_.rtlAgc = enable;
#if defined(HAVE_LIBRTLSDR)
    if (dev_) rtlsdr_set_agc_mode(dev_, enable ? 1 : 0);
#elif defined(_WIN32)
    if (dev_ && rtlApi().set_agc_mode) rtlApi().set_agc_mode(dev_, enable ? 1 : 0);
#endif
}

void RtlUsbDevice::setFrequencyCorrection(int ppm) {
    config_.frequencyCorrectionPpm = ppm;
#if defined(HAVE_LIBRTLSDR)
    if (dev_) rtlsdr_set_freq_correction(dev_, ppm);
#elif defined(_WIN32)
    if (dev_ && rtlApi().set_freq_correction) rtlApi().set_freq_correction(dev_, ppm);
#endif
}

void RtlUsbDevice::setDirectSampling(int mode) {
    config_.directSampling = mode;
#if defined(HAVE_LIBRTLSDR)
    if (dev_) rtlsdr_set_direct_sampling(dev_, mode);
#elif defined(_WIN32)
    if (dev_ && rtlApi().set_direct_sampling) rtlApi().set_direct_sampling(dev_, mode);
#endif
}

void RtlUsbDevice::setBiasTee(bool enable) {
    config_.biasTee = enable;
#if defined(_WIN32) && !defined(HAVE_LIBRTLSDR)
    if (dev_ && rtlApi().set_bias_tee) rtlApi().set_bias_tee(dev_, enable ? 1 : 0);
#endif
}

SdrStats RtlUsbDevice::getStats() const {
    std::lock_guard<std::mutex> lock(statsMutex_);
    return stats_;
}

void RtlUsbDevice::asyncReadLoop() {
#if defined(HAVE_LIBRTLSDR)
    if (!dev_) return;
    rtlsdr_read_async(dev_, rtlsdrAsyncCallback, this, 15, 16384);
#elif defined(_WIN32)
    if (!dev_ || !rtlApi().read_async) return;
    rtlApi().read_async(dev_, rtlsdrAsyncCallback, this, 15, 16384);
#endif
    isRunning_ = false;
}

} // namespace RTLSDR
