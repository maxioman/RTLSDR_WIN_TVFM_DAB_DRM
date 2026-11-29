#include "RtlTcpClient.hpp"

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#pragma comment(lib, "ws2_32.lib")
#else
#include <sys/types.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <netdb.h>
#include <unistd.h>
#include <fcntl.h>
#include <cerrno>
#endif

#include <cstring>
#include <chrono>
#include <iostream>

namespace RTLSDR {

#if defined(_WIN32)
namespace {
struct WsaGuard {
    bool ok = false;
    WsaGuard() {
        WSADATA wsa{};
        ok = (WSAStartup(MAKEWORD(2, 2), &wsa) == 0);
    }
    ~WsaGuard() {
        if (ok) WSACleanup();
    }
};
static WsaGuard& ensureWsa() {
    static WsaGuard guard;
    return guard;
}
} // namespace

static inline SOCKET toSocket(intptr_t s) {
    return (s < 0) ? INVALID_SOCKET : static_cast<SOCKET>(s);
}
static inline void closeSocket(intptr_t& s) {
    if (s >= 0) {
        SOCKET sock = static_cast<SOCKET>(s);
        shutdown(sock, SD_BOTH);
        closesocket(sock);
        s = -1;
    }
}
#else
static inline void closeSocket(intptr_t& s) {
    if (s >= 0) {
        int sock = static_cast<int>(s);
        shutdown(sock, SHUT_RDWR);
        ::close(sock);
        s = -1;
    }
}
#endif

static const char* getTunerName(uint32_t tunerType) {
    switch (tunerType) {
        case 1: return "Elonics E4000";
        case 2: return "Fitipower FC0012";
        case 3: return "Fitipower FC0013";
        case 4: return "FCI FC2580";
        case 5: return "Rafael Micro R820T";
        case 6: return "Rafael Micro R828D";
        default: return "Generic RTL2832U";
    }
}

RtlTcpClient::RtlTcpClient() {
#if defined(_WIN32)
    ensureWsa();
#endif
}

RtlTcpClient::~RtlTcpClient() {
    close();
}

bool RtlTcpClient::recvExact(uint8_t* dst, size_t len) {
    size_t total = 0;
    while (total < len) {
#if defined(_WIN32)
        int n = recv(toSocket(sockfd_), reinterpret_cast<char*>(dst + total), static_cast<int>(len - total), 0);
#else
        ssize_t n = recv(static_cast<int>(sockfd_), dst + total, len - total, 0);
#endif
        if (n <= 0) return false;
        total += static_cast<size_t>(n);
    }
    return true;
}

bool RtlTcpClient::open(const SdrConfig& config) {
    close();
    config_ = config;

#if defined(_WIN32)
    if (!ensureWsa().ok) {
        std::cerr << "[RtlTcpClient] WSAStartup failed\n";
        return false;
    }
#endif

    struct addrinfo hints{};
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    hints.ai_protocol = IPPROTO_TCP;

    struct addrinfo* result = nullptr;
    std::string portStr = std::to_string(config.remotePort);
    if (getaddrinfo(config.remoteHost.c_str(), portStr.c_str(), &hints, &result) != 0 || !result) {
        std::cerr << "[RtlTcpClient] Could not resolve host: " << config.remoteHost << "\n";
        return false;
    }

#if defined(_WIN32)
    SOCKET sock = socket(result->ai_family, result->ai_socktype, result->ai_protocol);
    if (sock == INVALID_SOCKET) {
        std::cerr << "[RtlTcpClient] Failed to create socket (WSA " << WSAGetLastError() << ")\n";
        freeaddrinfo(result);
        return false;
    }
    sockfd_ = static_cast<intptr_t>(sock);

    int rcvbuf = 2 * 1024 * 1024;
    setsockopt(sock, SOL_SOCKET, SO_RCVBUF, reinterpret_cast<const char*>(&rcvbuf), sizeof(rcvbuf));

    // Non-blocking connect with 3s timeout
    u_long nonBlocking = 1;
    ioctlsocket(sock, FIONBIO, &nonBlocking);

    int res = connect(sock, result->ai_addr, static_cast<int>(result->ai_addrlen));
    freeaddrinfo(result);

    if (res == SOCKET_ERROR) {
        int err = WSAGetLastError();
        if (err == WSAEWOULDBLOCK || err == WSAEINPROGRESS) {
            fd_set writeSet, errSet;
            FD_ZERO(&writeSet);
            FD_ZERO(&errSet);
            FD_SET(sock, &writeSet);
            FD_SET(sock, &errSet);
            struct timeval tv{3, 0};
            int sel = select(0, nullptr, &writeSet, &errSet, &tv);
            if (sel <= 0 || FD_ISSET(sock, &errSet)) {
                std::cerr << "[RtlTcpClient] Connection timed out / failed to "
                          << config.remoteHost << ":" << config.remotePort << "\n";
                closeSocket(sockfd_);
                return false;
            }
            int so_error = 0;
            int len = sizeof(so_error);
            getsockopt(sock, SOL_SOCKET, SO_ERROR, reinterpret_cast<char*>(&so_error), &len);
            if (so_error != 0) {
                std::cerr << "[RtlTcpClient] Connect error: WSA " << so_error << "\n";
                closeSocket(sockfd_);
                return false;
            }
        } else {
            std::cerr << "[RtlTcpClient] Connect failed: WSA " << err << "\n";
            closeSocket(sockfd_);
            return false;
        }
    }

    // Restore blocking mode + 3s receive timeout for handshake
    nonBlocking = 0;
    ioctlsocket(sock, FIONBIO, &nonBlocking);
    DWORD timeoutMs = 3000;
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&timeoutMs), sizeof(timeoutMs));
#else
    int sock = socket(result->ai_family, result->ai_socktype, result->ai_protocol);
    if (sock < 0) {
        std::cerr << "[RtlTcpClient] Failed to create socket\n";
        freeaddrinfo(result);
        return false;
    }
    sockfd_ = static_cast<intptr_t>(sock);

    int rcvbuf = 2 * 1024 * 1024;
    setsockopt(sock, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));

    int flags = fcntl(sock, F_GETFL, 0);
    fcntl(sock, F_SETFL, flags | O_NONBLOCK);

    int res = connect(sock, result->ai_addr, result->ai_addrlen);
    freeaddrinfo(result);

    if (res < 0 && errno == EINPROGRESS) {
        fd_set waitSet;
        FD_ZERO(&waitSet);
        FD_SET(sock, &waitSet);
        struct timeval tv{3, 0};
        if (select(sock + 1, nullptr, &waitSet, nullptr, &tv) > 0) {
            int so_error = 0;
            socklen_t len = sizeof(so_error);
            getsockopt(sock, SOL_SOCKET, SO_ERROR, &so_error, &len);
            if (so_error != 0) {
                std::cerr << "[RtlTcpClient] Connect error: " << strerror(so_error) << "\n";
                closeSocket(sockfd_);
                return false;
            }
        } else {
            std::cerr << "[RtlTcpClient] Connection timed out to " << config.remoteHost << ":" << config.remotePort << "\n";
            closeSocket(sockfd_);
            return false;
        }
    } else if (res < 0) {
        std::cerr << "[RtlTcpClient] Connect failed: " << strerror(errno) << "\n";
        closeSocket(sockfd_);
        return false;
    }

    fcntl(sock, F_SETFL, flags);
    struct timeval rcvTv{3, 0};
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &rcvTv, sizeof(rcvTv));
#endif

    // Read initial 12-byte handshake ("RTL0" + tunerType + gainCount)
    uint8_t handshake[12];
    if (recvExact(handshake, 12) &&
        handshake[0] == 'R' && handshake[1] == 'T' && handshake[2] == 'L' && handshake[3] == '0') {
        uint32_t tunerType = (static_cast<uint32_t>(handshake[4]) << 24) |
                             (static_cast<uint32_t>(handshake[5]) << 16) |
                             (static_cast<uint32_t>(handshake[6]) << 8)  |
                             static_cast<uint32_t>(handshake[7]);
        uint32_t gainCount = (static_cast<uint32_t>(handshake[8]) << 24) |
                             (static_cast<uint32_t>(handshake[9]) << 16) |
                             (static_cast<uint32_t>(handshake[10]) << 8) |
                             static_cast<uint32_t>(handshake[11]);

        std::lock_guard<std::mutex> lock(statsMutex_);
        stats_.connected = true;
        stats_.deviceName = std::string("rtl_tcp @ ") + config.remoteHost + ":" + std::to_string(config.remotePort);
        stats_.tunerType = getTunerName(tunerType);
        stats_.bytesReceived = 0;
        std::cout << "[RtlTcpClient] Handshake OK: " << stats_.tunerType << " (" << gainCount << " gain levels)\n";
    } else {
        std::cerr << "[RtlTcpClient] Invalid handshake response from rtl_tcp\n";
        closeSocket(sockfd_);
        return false;
    }

    // Clear receive timeout for continuous streaming
#if defined(_WIN32)
    DWORD noTimeout = 0;
    setsockopt(toSocket(sockfd_), SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&noTimeout), sizeof(noTimeout));
#else
    struct timeval zeroTv{0, 0};
    setsockopt(static_cast<int>(sockfd_), SOL_SOCKET, SO_RCVTIMEO, &zeroTv, sizeof(zeroTv));
#endif

    // Send initial configuration commands
    setDirectSampling(config_.directSampling);
    setSampleRate(config_.sampleRateHz);
    setFrequency(config_.frequencyHz);
    if (config_.tunerAgc) {
        setTunerAgc(true);
    } else {
        setGain(config_.tunerGainTenthsDb);
    }
    setRtlAgc(config_.rtlAgc);
    setFrequencyCorrection(config_.frequencyCorrectionPpm);
    if (config_.biasTee) {
        setBiasTee(true);
    }

    shouldStop_ = false;
    isRunning_ = true;
    workerThread_ = std::thread(&RtlTcpClient::networkThreadLoop, this);
    return true;
}

void RtlTcpClient::close() {
    shouldStop_ = true;
    closeSocket(sockfd_);
    if (workerThread_.joinable()) {
        workerThread_.join();
    }
    isRunning_ = false;

    std::lock_guard<std::mutex> lock(statsMutex_);
    stats_.connected = false;
    stats_.currentKBytesPerSec = 0.0f;
}

bool RtlTcpClient::sendCommand(uint8_t cmd, uint32_t param) {
    if (sockfd_ < 0) return false;
    uint8_t packet[5];
    packet[0] = cmd;
    packet[1] = static_cast<uint8_t>((param >> 24) & 0xFF);
    packet[2] = static_cast<uint8_t>((param >> 16) & 0xFF);
    packet[3] = static_cast<uint8_t>((param >> 8) & 0xFF);
    packet[4] = static_cast<uint8_t>(param & 0xFF);
#if defined(_WIN32)
    return send(toSocket(sockfd_), reinterpret_cast<const char*>(packet), 5, 0) == 5;
#else
    return send(static_cast<int>(sockfd_), packet, 5, 0) == 5;
#endif
}

void RtlTcpClient::setFrequency(uint32_t frequencyHz) {
    config_.frequencyHz = frequencyHz;
    int64_t hwFreq = static_cast<int64_t>(frequencyHz) + config_.upconverterOffsetHz;
    if (hwFreq < 0) hwFreq = 0;
    sendCommand(0x01, static_cast<uint32_t>(hwFreq));
}

void RtlTcpClient::setSampleRate(uint32_t sampleRateHz) {
    config_.sampleRateHz = sampleRateHz;
    sendCommand(0x02, sampleRateHz);
}

void RtlTcpClient::setGain(int gainTenthsDb) {
    config_.tunerAgc = false;
    config_.tunerGainTenthsDb = gainTenthsDb;
    sendCommand(0x03, 1);
    sendCommand(0x04, static_cast<uint32_t>(gainTenthsDb));
}

void RtlTcpClient::setTunerAgc(bool enable) {
    config_.tunerAgc = enable;
    sendCommand(0x03, enable ? 0 : 1);
}

void RtlTcpClient::setRtlAgc(bool enable) {
    config_.rtlAgc = enable;
    sendCommand(0x08, enable ? 1 : 0);
}

void RtlTcpClient::setFrequencyCorrection(int ppm) {
    config_.frequencyCorrectionPpm = ppm;
    sendCommand(0x05, static_cast<uint32_t>(ppm));
}

void RtlTcpClient::setDirectSampling(int mode) {
    config_.directSampling = mode;
    sendCommand(0x09, static_cast<uint32_t>(mode));
}

void RtlTcpClient::setBiasTee(bool enable) {
    config_.biasTee = enable;
    sendCommand(0x0E, enable ? 1u : 0u);
}

SdrStats RtlTcpClient::getStats() const {
    std::lock_guard<std::mutex> lock(statsMutex_);
    return stats_;
}

void RtlTcpClient::networkThreadLoop() {
    constexpr size_t CHUNK_SIZE = 64 * 1024;
    std::vector<uint8_t> buffer(CHUNK_SIZE);

    auto lastTime = std::chrono::steady_clock::now();
    uint64_t bytesSinceLastRate = 0;

    while (!shouldStop_ && sockfd_ >= 0) {
#if defined(_WIN32)
        int received = recv(toSocket(sockfd_), reinterpret_cast<char*>(buffer.data()), static_cast<int>(CHUNK_SIZE), 0);
#else
        ssize_t received = recv(static_cast<int>(sockfd_), buffer.data(), CHUNK_SIZE, 0);
#endif
        if (received > 0) {
            if (callback_) {
                callback_(buffer.data(), static_cast<size_t>(received));
            }

            bytesSinceLastRate += static_cast<uint64_t>(received);
            auto now = std::chrono::steady_clock::now();
            float elapsed = std::chrono::duration<float>(now - lastTime).count();
            if (elapsed >= 0.5f) {
                std::lock_guard<std::mutex> lock(statsMutex_);
                stats_.bytesReceived += bytesSinceLastRate;
                stats_.currentKBytesPerSec = (static_cast<float>(bytesSinceLastRate) / 1024.0f) / elapsed;
                bytesSinceLastRate = 0;
                lastTime = now;
            }
        } else if (received == 0) {
            if (!shouldStop_) {
                std::cerr << "[RtlTcpClient] Server disconnected\n";
            }
            break;
        } else {
#if defined(_WIN32)
            int err = WSAGetLastError();
            if (err == WSAEWOULDBLOCK || err == WSAEINTR) continue;
            if (!shouldStop_) {
                std::cerr << "[RtlTcpClient] recv error: WSA " << err << "\n";
            }
#else
            if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) continue;
            if (!shouldStop_) {
                std::cerr << "[RtlTcpClient] recv error: " << strerror(errno) << "\n";
            }
#endif
            break;
        }
    }

    std::lock_guard<std::mutex> lock(statsMutex_);
    stats_.connected = false;
    stats_.currentKBytesPerSec = 0.0f;
    isRunning_ = false;
}

} // namespace RTLSDR
