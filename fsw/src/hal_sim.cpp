#include "asterix/hal.hpp"

#include <chrono>
#include <cstring>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace asterix::hal {

namespace {
#ifdef _WIN32
using NativeSocket = SOCKET;
constexpr NativeSocket kInvalidNativeSocket = INVALID_SOCKET;
#else
using NativeSocket = int;
constexpr NativeSocket kInvalidNativeSocket = -1;
#endif
}  // namespace

UdpSilLink::~UdpSilLink() { close(); }

bool UdpSilLink::bind_port(uint16_t port) noexcept {
    close();
#ifdef _WIN32
    WSADATA wsa{};
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
        return false;
    }
    wsa_initialized_ = true;
#endif

    NativeSocket s = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s == kInvalidNativeSocket) {
        close();
        return false;
    }

    int reuse = 1;
    ::setsockopt(s, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&reuse), sizeof(reuse));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons(port);

    if (::bind(s, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) != 0) {
#ifdef _WIN32
        ::closesocket(s);
#else
        ::close(s);
#endif
        close();
        return false;
    }

    sock_ = static_cast<std::uintptr_t>(s);
    return true;
}

void UdpSilLink::close() noexcept {
    const NativeSocket s = static_cast<NativeSocket>(sock_);
    if (s != kInvalidNativeSocket) {
#ifdef _WIN32
        ::closesocket(s);
#else
        ::close(s);
#endif
        sock_ = static_cast<std::uintptr_t>(kInvalidNativeSocket);
    }
    has_peer_ = false;
#ifdef _WIN32
    if (wsa_initialized_) {
        WSACleanup();
        wsa_initialized_ = false;
    }
#endif
}

bool UdpSilLink::send(const uint8_t* data, std::size_t len) noexcept {
    const NativeSocket s = static_cast<NativeSocket>(sock_);
    if (s == kInvalidNativeSocket || !has_peer_ || data == nullptr || len == 0) {
        return false;
    }
    const int sent = ::sendto(
        s, reinterpret_cast<const char*>(data), static_cast<int>(len), 0,
        reinterpret_cast<const sockaddr*>(peer_addr_), peer_len_);
    return sent == static_cast<int>(len);
}

int UdpSilLink::recv(uint8_t* buf, std::size_t max_len, int timeout_ms) noexcept {
    const NativeSocket s = static_cast<NativeSocket>(sock_);
    if (s == kInvalidNativeSocket || buf == nullptr || max_len == 0) {
        return -1;
    }

    fd_set readfds;
    FD_ZERO(&readfds);
    FD_SET(s, &readfds);

    timeval tv{};
    tv.tv_sec = timeout_ms / 1000;
    tv.tv_usec = (timeout_ms % 1000) * 1000;

#ifdef _WIN32
    const int ready = ::select(0, &readfds, nullptr, nullptr, timeout_ms >= 0 ? &tv : nullptr);
#else
    const int ready = ::select(s + 1, &readfds, nullptr, nullptr, timeout_ms >= 0 ? &tv : nullptr);
#endif
    if (ready <= 0) {
        return ready;
    }

    sockaddr_storage src{};
    socklen_t src_len = sizeof(src);
    const int n = ::recvfrom(
        s, reinterpret_cast<char*>(buf), static_cast<int>(max_len), 0,
        reinterpret_cast<sockaddr*>(&src), &src_len);
    if (n > 0 && static_cast<std::size_t>(src_len) <= sizeof(peer_addr_)) {
        std::memcpy(peer_addr_, &src, static_cast<std::size_t>(src_len));
        peer_len_ = static_cast<int>(src_len);
        has_peer_ = true;
    }
    return n;
}

uint64_t SystemClock::monotonic_ms() const noexcept {
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(now).count());
}

}  // namespace asterix::hal
