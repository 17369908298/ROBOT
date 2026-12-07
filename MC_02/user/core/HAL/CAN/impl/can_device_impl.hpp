#pragma once
#include "../interface/can_device.hpp"
#include "../../FDCAN/interface/fdcan_device.hpp"

namespace HAL::CAN
{

class CanDevice : public ICanDevice
{
  public:
    bool bind(FDCAN::IFdcanDevice &device);
    const FDCAN::IFdcanDevice *physical_device() const { return device_; }

    void init() override;
    bool start() override;
    bool send(const Frame &frame) override;
    bool receive(Frame &frame) override;
    void register_rx_callback(RxCallback callback) override;
    void trigger_rx_callbacks(const Frame &frame) override;

  private:
    static constexpr unsigned kMaxCallbacks = 4;
    FDCAN::IFdcanDevice *device_ = nullptr;
    RxCallback callbacks_[kMaxCallbacks]{};
    unsigned callback_count_ = 0;
    bool start_requested_ = false;
};

} // namespace HAL::CAN
