#pragma once

#include "communication/wire_protocol.hpp"
#include <cstddef>
#include <cstdint>

namespace Communication::BoardWire
{
constexpr uint8_t kMagic = 0xa5;
constexpr uint8_t kToChassis = 0x31;
constexpr uint8_t kToGimbal = 0x32;
constexpr uint32_t kBaud = 230400;
constexpr uint32_t kPeriodMs = 8;
constexpr size_t kSeq = 2;
constexpr size_t kBoot = 4;
constexpr size_t kTick = 8;
constexpr size_t kRemoteTick = 12;
constexpr size_t kRemote = 16;
constexpr size_t kRemoteSize = 18;
constexpr size_t kHeading = 34;
constexpr size_t kYawJoint = 42;
constexpr size_t kGate = 50;
constexpr size_t kHost = 58;
constexpr size_t kOdometry = 12;
constexpr size_t kRadar = 48;
constexpr size_t kReferee = 76;
constexpr size_t kTask = 124;
constexpr size_t kToChassisSize = 80;
constexpr size_t kToGimbalSize = 134;
constexpr size_t kMaxEncoded = kToGimbalSize + 1;
constexpr size_t kMaxWire = kMaxEncoded + 1;

constexpr uint32_t ReadU32(const uint8_t *p)
{
    return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}

constexpr void WriteU32(uint8_t *p, uint32_t value)
{
    for (size_t i = 0; i < 4; ++i)
        p[i] = uint8_t(value >> (8 * i));
}

constexpr uint32_t WireTimeMs(size_t raw_size)
{
    return uint32_t(((raw_size + 2) * 10000 + kBaud - 1) / kBaud);
}

// A zero source tick is reserved for an unpublished sample.
constexpr uint32_t LocalSampleTick(uint32_t source, uint32_t sent, uint32_t received, uint32_t wire_ms)
{
    const uint32_t age = sent - source;
    if (source == 0 || age > 0x7fffffffU)
        return 0;
    const uint32_t tick = received - age - wire_ms;
    return tick == 0 ? UINT32_MAX : tick;
}

constexpr size_t Encode(uint8_t *raw, size_t size, uint8_t *wire, size_t capacity)
{
    if (size < 2 || capacity < 2)
        return 0;
    WriteU16(raw + size - 2, Crc16Ccitt(raw, size - 2));
    const auto encoded = CobsEncode(raw, size, wire, capacity - 1);
    if (!encoded)
        return 0;
    wire[encoded] = 0;
    return encoded + 1;
}

class Stream
{
public:
    enum class Result { Pending, Ok, FramingError, CrcError };

    void reset()
    {
        size_ = 0;
        discard_ = false;
    }

    Result push(uint8_t byte, uint8_t direction, uint8_t *raw, size_t raw_size)
    {
        if (byte != 0)
        {
            if (size_ == sizeof(encoded_))
                discard_ = true;
            if (!discard_)
                encoded_[size_++] = byte;
            return Result::Pending;
        }

        if (!size_)
            return Result::Pending;
        const size_t decoded = discard_ ? 0 : CobsDecode(encoded_, size_, raw, raw_size);
        reset();
        if (decoded != raw_size || raw[0] != kMagic || raw[1] != direction)
            return Result::FramingError;
        if (ReadU16(raw + decoded - 2) != Crc16Ccitt(raw, decoded - 2))
            return Result::CrcError;
        return Result::Ok;
    }

private:
    uint8_t encoded_[kMaxEncoded]{};
    size_t size_ = 0;
    bool discard_ = false;
};
} // namespace Communication::BoardWire
