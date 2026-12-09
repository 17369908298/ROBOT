#pragma once

#include <cstddef>
#include <cstdint>

namespace HAL {
namespace ClassicCan {

struct Frame
{
    uint32_t id = 0;
    uint8_t data[8]{};
    uint8_t dlc = 0;
    bool is_extended_id = false;
    bool is_remote_frame = false;
};

constexpr bool valid(const Frame &frame)
{
    return frame.dlc <= sizeof(frame.data) &&
           frame.id <= (frame.is_extended_id ? 0x1FFFFFFFU : 0x7FFU);
}

enum class TxResult : uint8_t
{
    Queued,
    NotStarted,
    InvalidFrame,
    QueueFull,
    HardwareError
};

using RxCallback = void (*)(void *context, const Frame &frame);

class ICanPort
{
public:
    virtual ~ICanPort() = default;

    // Queued means the controller accepted the request.
    virtual TxResult send_classic(const Frame &frame) = 0;
    virtual bool is_ready() const = 0;
    // Register during board initialization. A frame lives only during the callback.
    virtual bool register_classic_rx_callback(RxCallback callback, void *context) = 0;
};

class RxCallbacks
{
public:
    bool add(RxCallback callback, void *context)
    {
        if (callback == nullptr)
            return false;
        for (std::size_t i = 0; i < size_; ++i)
        {
            if (entries_[i].callback == callback && entries_[i].context == context)
                return true;
        }
        if (size_ == sizeof(entries_) / sizeof(entries_[0]))
            return false;
        entries_[size_++] = {callback, context};
        return true;
    }

    bool empty() const { return size_ == 0; }

    void publish(const Frame &frame) const
    {
        for (std::size_t i = 0; i < size_; ++i)
            entries_[i].callback(entries_[i].context, frame);
    }

private:
    struct Entry
    {
        RxCallback callback;
        void *context;
    };

    Entry entries_[4]{};
    std::size_t size_ = 0;
};

} // namespace ClassicCan
} // namespace HAL
