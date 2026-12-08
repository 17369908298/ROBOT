#include "fdcan_device_impl.hpp"

#include <cstring>

namespace HAL {
namespace FDCAN {

FdcanDevice::FdcanDevice(FDCAN_HandleTypeDef &handle, IRQn_Type irq) : handle_(handle), irq_(irq)
{
}

bool FdcanDevice::start()
{
    if (started_)
        return true;
    if (handle_.Init.RxFifo0ElmtsNbr == 0 || handle_.Init.StdFiltersNbr == 0 ||
        handle_.Init.FrameFormat != FDCAN_FRAME_CLASSIC)
        return false;

    FDCAN_FilterTypeDef filter{};
    filter.IdType = FDCAN_STANDARD_ID;
    filter.FilterType = FDCAN_FILTER_MASK;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    if (HAL_FDCAN_ConfigFilter(&handle_, &filter) != HAL_OK ||
        HAL_FDCAN_ConfigGlobalFilter(&handle_, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_ACCEPT_IN_RX_FIFO0,
                                    FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK ||
        HAL_FDCAN_Start(&handle_) != HAL_OK)
        return false;

    started_ = true;
    if (HAL_FDCAN_ActivateNotification(&handle_, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) == HAL_OK)
        return true;

    started_ = false;
    HAL_FDCAN_Stop(&handle_);
    return false;
}

bool FdcanDevice::is_ready() const
{
    return started_;
}

ClassicCan::TxResult FdcanDevice::send_classic(const ClassicCan::Frame &frame)
{
    using ClassicCan::TxResult;
    if (!ClassicCan::valid(frame))
        return TxResult::InvalidFrame;
    if (!started_)
        return TxResult::NotStarted;
    if (HAL_FDCAN_GetTxFifoFreeLevel(&handle_) == 0U)
        return TxResult::QueueFull;

    FDCAN_TxHeaderTypeDef header{};
    header.Identifier = frame.id;
    header.IdType = frame.is_extended_id ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID;
    header.TxFrameType = frame.is_remote_frame ? FDCAN_REMOTE_FRAME : FDCAN_DATA_FRAME;
    // CubeH7 in this board uses unshifted DLC values. Classic DLC equals byte count.
    header.DataLength = frame.dlc;
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch = FDCAN_BRS_OFF;
    header.FDFormat = FDCAN_CLASSIC_CAN;
    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    return HAL_FDCAN_AddMessageToTxFifoQ(&handle_, &header, frame.data) == HAL_OK
               ? TxResult::Queued
               : TxResult::HardwareError;
}

bool FdcanDevice::register_classic_rx_callback(ClassicCan::RxCallback callback, void *context)
{
    return !started_ && callbacks_.add(callback, context);
}

void FdcanDevice::on_new_message()
{
    if (started_ && !deferred_)
        drain_fifo0();
}

void FdcanDevice::poll_retry()
{
    if (deferred_ && ticks_left_ != 0U && --ticks_left_ == 0U)
        NVIC_SetPendingIRQ(irq_);
}

void FdcanDevice::on_software_irq()
{
    if (deferred_ && ticks_left_ == 0U)
        drain_fifo0();
}

void FdcanDevice::defer_fifo0(uint8_t ticks)
{
    __HAL_FDCAN_DISABLE_IT(&handle_, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    ticks_left_ = ticks;
    deferred_ = true;
}

void FdcanDevice::drain_fifo0()
{
    constexpr uint8_t max_error_delay = 32;
    const auto depth = handle_.Init.RxFifo0ElmtsNbr;
    const auto budget = depth < 64U ? depth : 64U;
    // The vendored HAL copies according to the raw DLC before the caller can validate it.
    uint8_t payload[64];
    uint32_t count = 0;
    for (; count < budget; ++count)
    {
        if (HAL_FDCAN_GetRxFifoFillLevel(&handle_, FDCAN_RX_FIFO0) == 0U)
            break;

        FDCAN_RxHeaderTypeDef header{};
        if (HAL_FDCAN_GetRxMessage(&handle_, FDCAN_RX_FIFO0, &header, payload) != HAL_OK)
        {
            defer_fifo0(error_delay_);
            if (error_delay_ < max_error_delay)
                error_delay_ *= 2;
            return;
        }
        error_delay_ = 1;

        ClassicCan::Frame frame;
        frame.id = header.Identifier;
        frame.is_extended_id = header.IdType == FDCAN_EXTENDED_ID;
        frame.is_remote_frame = header.RxFrameType == FDCAN_REMOTE_FRAME;
        if (header.FDFormat != FDCAN_CLASSIC_CAN || header.BitRateSwitch != FDCAN_BRS_OFF ||
            (header.IdType != FDCAN_STANDARD_ID && header.IdType != FDCAN_EXTENDED_ID) ||
            (header.RxFrameType != FDCAN_DATA_FRAME && header.RxFrameType != FDCAN_REMOTE_FRAME) ||
            header.DataLength > sizeof(frame.data))
            continue;

        frame.dlc = static_cast<uint8_t>(header.DataLength);
        if (!ClassicCan::valid(frame))
            continue;
        if (!frame.is_remote_frame)
            std::memcpy(frame.data, payload, frame.dlc);
        callbacks_.publish(frame);
    }

    // A frame arriving after an empty sample has its own RF0N notification.
    if (count == budget && HAL_FDCAN_GetRxFifoFillLevel(&handle_, FDCAN_RX_FIFO0) != 0U)
        defer_fifo0(1);
    else if (deferred_)
    {
        error_delay_ = 1;
        deferred_ = false;
        __HAL_FDCAN_ENABLE_IT(&handle_, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    }
}

} // namespace FDCAN
} // namespace HAL
