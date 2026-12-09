#pragma once

#include <cstddef>
#include <cstdint>

namespace asterix::hal {

/// Abstract telemetry/telecommand radio & SIL transport interface (STM32/FreeRTOS HIL-ready).
class IRadioLink {
public:
    virtual ~IRadioLink() = default;
    virtual bool send(const uint8_t* data, std::size_t len) noexcept = 0;
    virtual int recv(uint8_t* buf, std::size_t max_len, int timeout_ms) noexcept = 0;
};

/// Monotonic onboard clock abstraction.
class IClock {
public:
    virtual ~IClock() = default;
    virtual uint64_t monotonic_ms() const noexcept = 0;
};

/// Cross-platform UDP SIL transport (WinSock2 on Windows, BSD sockets on POSIX).
class UdpSilLink final : public IRadioLink {
public:
    UdpSilLink() noexcept = default;
    ~UdpSilLink() override;

    UdpSilLink(const UdpSilLink&) = delete;
    UdpSilLink& operator=(const UdpSilLink&) = delete;

    bool bind_port(uint16_t port) noexcept;
    void close() noexcept;

    bool send(const uint8_t* data, std::size_t len) noexcept override;
    int recv(uint8_t* buf, std::size_t max_len, int timeout_ms) noexcept override;

private:
    std::uintptr_t sock_{~static_cast<std::uintptr_t>(0)};
    bool has_peer_{false};
    alignas(8) unsigned char peer_addr_[32]{};
    int peer_len_{0};
    bool wsa_initialized_{false};
};

class SystemClock final : public IClock {
public:
    uint64_t monotonic_ms() const noexcept override;
};

}  // namespace asterix::hal
