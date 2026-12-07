#include "can_device_impl.hpp"
#include <cstring>

namespace HAL::CAN
{

static Frame to_can(const FDCAN::Frame &frame)
{
    Frame result{};
    result.id = frame.id;
    result.dlc = frame.dlc;
    result.is_extended_id = frame.is_extended_id;
    result.is_remote_frame = frame.is_remote_frame;
    std::memcpy(result.data, frame.data, sizeof(result.data));
    return result;
}

bool CanDevice::bind(FDCAN::IFdcanDevice &device)
{
    if (!device.register_rx_callback([this](const FDCAN::Frame &frame) {
            trigger_rx_callbacks(to_can(frame));
        }))
    {
        return false;
    }
    device_ = &device;
    return true;
}

void CanDevice::init()
{
    if (device_ != nullptr)
    {
        device_->init();
    }
}

bool CanDevice::start()
{
    if (device_ == nullptr)
    {
        return false;
    }
    // 通知开启后可能立即进入回调，注册表须先冻结。
    start_requested_ = true;
    return device_->start();
}

bool CanDevice::send(const Frame &frame)
{
    if (device_ == nullptr || frame.dlc > sizeof(frame.data))
    {
        return false;
    }

    FDCAN::Frame output{};
    output.id = frame.id;
    output.dlc = frame.dlc;
    output.is_extended_id = frame.is_extended_id;
    output.is_remote_frame = frame.is_remote_frame;
    // bxCAN 的 mailbox 是 HAL 输出参数，本接口从不返回它。不要把它当成 FDCAN marker。
    if (!output.is_remote_frame)
    {
        std::memcpy(output.data, frame.data, output.dlc);
    }
    return device_->send(output);
}

bool CanDevice::receive(Frame &frame)
{
    FDCAN::Frame input{};
    if (device_ == nullptr || !device_->receive(input))
    {
        return false;
    }
    frame = to_can(input);
    return true;
}

void CanDevice::register_rx_callback(RxCallback callback)
{
    if (device_ == nullptr || start_requested_ || callback == nullptr || callback_count_ == kMaxCallbacks)
    {
        return;
    }
    for (unsigned i = 0; i < callback_count_; ++i)
    {
        if (callbacks_[i] == callback)
        {
            return;
        }
    }
    callbacks_[callback_count_++] = callback;
}

void CanDevice::trigger_rx_callbacks(const Frame &frame)
{
    for (unsigned i = 0; i < callback_count_; ++i)
    {
        callbacks_[i](frame);
    }
}

} // namespace HAL::CAN
