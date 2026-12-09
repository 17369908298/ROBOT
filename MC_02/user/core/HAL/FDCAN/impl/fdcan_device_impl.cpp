#include "fdcan_device_impl.hpp"

#include <cstring>

namespace HAL {
namespace FDCAN {

static_assert(FDCAN_DLC_BYTES_0 == 0U && FDCAN_DLC_BYTES_1 == 1U && FDCAN_DLC_BYTES_2 == 2U &&
              FDCAN_DLC_BYTES_3 == 3U && FDCAN_DLC_BYTES_4 == 4U && FDCAN_DLC_BYTES_5 == 5U &&
              FDCAN_DLC_BYTES_6 == 6U && FDCAN_DLC_BYTES_7 == 7U && FDCAN_DLC_BYTES_8 == 8U,
              "MC_02 requires the unshifted STM32H7 Classic CAN DLC encoding");

FdcanDevice::FdcanDevice(FDCAN_HandleTypeDef &handle, IRQn_Type irq0, IRQn_Type irq1)
    : handle_(handle), irq0_(irq0), irq1_(irq1)
{
}

bool FdcanDevice::start()
{
    const auto mask = __get_PRIMASK();
    __disable_irq();
    const auto state = diagnostics_.state;
    if (state != StartState::NotStarted && state != StartState::RetryableFailure)
    {
        __set_PRIMASK(mask);
        return state == StartState::Ready;
    }

    // Both IRQ handlers enter the same HAL dispatcher. Preserve pending flags.
    const bool irq0_enabled = NVIC_GetEnableIRQ(irq0_) != 0U;
    const bool irq1_enabled = NVIC_GetEnableIRQ(irq1_) != 0U;
    NVIC_DisableIRQ(irq0_);
    NVIC_DisableIRQ(irq1_);
    diagnostics_.state = StartState::Starting;
    __set_PRIMASK(mask);

    const auto error = start_hardware();
    // This HAL rejects notification before writing IE if its state is invalid.
    // Only a successful Start followed by notification failure requires Stop.
    const bool rollback_failed = error == StartError::Notification && HAL_FDCAN_Stop(&handle_) != HAL_OK;
    const auto finish_mask = __get_PRIMASK();
    __disable_irq();
    if (error != StartError::None)
        diagnostics_.last_start_error = error;
    if (rollback_failed)
        diagnostics_.state = StartState::RollbackFailed;
    else
    {
        diagnostics_.state = error == StartError::None ? StartState::Ready : StartState::RetryableFailure;
        if (irq0_enabled)
            NVIC_EnableIRQ(irq0_);
        if (irq1_enabled)
            NVIC_EnableIRQ(irq1_);
    }
    __set_PRIMASK(finish_mask);
    return error == StartError::None;
}

StartError FdcanDevice::start_hardware()
{
    if (handle_.Init.RxFifo0ElmtsNbr == 0 || handle_.Init.StdFiltersNbr == 0 ||
        handle_.Init.FrameFormat != FDCAN_FRAME_CLASSIC)
        return StartError::InvalidConfiguration;

    FDCAN_FilterTypeDef filter{};
    filter.IdType = FDCAN_STANDARD_ID;
    filter.FilterType = FDCAN_FILTER_MASK;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    if (HAL_FDCAN_ConfigFilter(&handle_, &filter) != HAL_OK)
        return StartError::Filter;
    if (HAL_FDCAN_ConfigGlobalFilter(&handle_, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_ACCEPT_IN_RX_FIFO0,
                                    FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK)
        return StartError::GlobalFilter;
    if (HAL_FDCAN_Start(&handle_) != HAL_OK)
        return StartError::Start;

    constexpr uint32_t events = FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST | FDCAN_IT_BUS_OFF;
    return HAL_FDCAN_ActivateNotification(&handle_, events, 0) == HAL_OK
               ? StartError::None
               : StartError::Notification;
}

bool FdcanDevice::is_ready() const
{
    return diagnostics_.state == StartState::Ready;
}

PortDiagnostics FdcanDevice::diagnostics() const
{
    const auto mask = __get_PRIMASK();
    __disable_irq();
    const PortDiagnostics snapshot{diagnostics_.state, diagnostics_.last_start_error, diagnostics_.rx_read_errors,
                                  diagnostics_.fifo0_lost_events, diagnostics_.bus_off_transitions};
    __set_PRIMASK(mask);
    return snapshot;
}

ClassicCan::TxResult FdcanDevice::send_classic(const ClassicCan::Frame &frame)
{
    using ClassicCan::TxResult;
    if (!ClassicCan::valid(frame))
        return TxResult::InvalidFrame;
    if (!is_ready())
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
    const auto mask = __get_PRIMASK();
    __disable_irq();
    const auto state = diagnostics_.state;
    const bool registered = (state == StartState::NotStarted || state == StartState::RetryableFailure) &&
                            callbacks_.add(callback, context);
    __set_PRIMASK(mask);
    return registered;
}

void FdcanDevice::on_fifo0_interrupt(uint32_t interrupts)
{
    if (!is_ready())
        return;
    if ((interrupts & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) != 0U)
        ++diagnostics_.fifo0_lost_events;
    if ((interrupts & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != 0U && !deferred_)
        drain_fifo0();
}

void FdcanDevice::on_error_status(uint32_t interrupts)
{
    if (is_ready() && (interrupts & FDCAN_IT_BUS_OFF) != 0U)
        ++diagnostics_.bus_off_transitions;
}

void FdcanDevice::poll_retry()
{
    if (deferred_ && ticks_left_ != 0U && --ticks_left_ == 0U)
        NVIC_SetPendingIRQ(irq0_);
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
            ++diagnostics_.rx_read_errors;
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
