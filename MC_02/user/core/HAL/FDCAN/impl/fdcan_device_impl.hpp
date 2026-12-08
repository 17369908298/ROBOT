#pragma once

#include "../interface/fdcan_bus.hpp"
#include "fdcan.h"

namespace HAL {
namespace FDCAN {

class FdcanDevice final : public ClassicCan::ICanPort
{
public:
    FdcanDevice(FDCAN_HandleTypeDef &handle, IRQn_Type irq);

    bool start();
    bool is_ready() const override;
    ClassicCan::TxResult send_classic(const ClassicCan::Frame &frame) override;
    bool register_classic_rx_callback(ClassicCan::RxCallback callback, void *context) override;

    bool owns(const FDCAN_HandleTypeDef *handle) const { return handle == &handle_; }
    void on_new_message();
    void poll_retry();
    void on_software_irq();

private:
    void drain_fifo0();
    void defer_fifo0(uint8_t ticks);

    FDCAN_HandleTypeDef &handle_;
    IRQn_Type irq_;
    ClassicCan::RxCallbacks callbacks_;
    volatile bool started_ = false;
    volatile bool deferred_ = false;
    volatile uint8_t ticks_left_ = 0;
    uint8_t error_delay_ = 1;
};

} // namespace FDCAN
} // namespace HAL
