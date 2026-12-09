#pragma once

#include "../interface/fdcan_bus.hpp"
#include "fdcan.h"

namespace HAL {
namespace FDCAN {

class FdcanDevice final : public ClassicCan::ICanPort
{
public:
    FdcanDevice(FDCAN_HandleTypeDef &handle, IRQn_Type irq0, IRQn_Type irq1);

    bool start();
    bool is_ready() const override;
    ClassicCan::TxResult send_classic(const ClassicCan::Frame &frame) override;
    bool register_classic_rx_callback(ClassicCan::RxCallback callback, void *context) override;

    bool owns(const FDCAN_HandleTypeDef *handle) const { return handle == &handle_; }
    PortDiagnostics diagnostics() const;
    void on_fifo0_interrupt(uint32_t interrupts);
    void on_error_status(uint32_t interrupts);
    void poll_retry();
    void on_software_irq();

private:
    StartError start_hardware();
    void drain_fifo0();
    void defer_fifo0(uint8_t ticks);

    FDCAN_HandleTypeDef &handle_;
    IRQn_Type irq0_;
    IRQn_Type irq1_;
    ClassicCan::RxCallbacks callbacks_;
    volatile PortDiagnostics diagnostics_{StartState::NotStarted, StartError::None, 0, 0, 0};
    volatile bool deferred_ = false;
    volatile uint8_t ticks_left_ = 0;
    uint8_t error_delay_ = 1;
};

} // namespace FDCAN
} // namespace HAL
