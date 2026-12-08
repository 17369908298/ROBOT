#include "can_device_impl.hpp"
#include <cstring>

namespace HAL::CAN
{

// CanDevice实现
CanDevice::CanDevice(CAN_HandleTypeDef *handle, uint32_t filter_bank, uint32_t fifo)
    : handle_(handle), filter_bank_(filter_bank), fifo_(fifo), mailbox_(0)
{
}

void CanDevice::init()
{
    configure_filter();
}

void CanDevice::start()
{
    HAL_CAN_Start(handle_);

    // 设置中断
    if (fifo_ == CAN_FILTER_FIFO0)
    {
        HAL_CAN_ActivateNotification(handle_, CAN_IT_RX_FIFO0_MSG_PENDING);
    }
    else if (fifo_ == CAN_FILTER_FIFO1)
    {
        HAL_CAN_ActivateNotification(handle_, CAN_IT_RX_FIFO1_MSG_PENDING);
    }
}

bool CanDevice::send(const Frame &frame)
{
    return enqueue(frame) == ClassicCan::TxResult::Queued;
}

ClassicCan::TxResult CanDevice::send_classic(const ClassicCan::Frame &frame)
{
    if (!ClassicCan::valid(frame))
        return ClassicCan::TxResult::InvalidFrame;
    if (!is_ready())
        return ClassicCan::TxResult::NotStarted;

    Frame native{};
    native.id = frame.id;
    native.dlc = frame.dlc;
    native.is_extended_id = frame.is_extended_id;
    native.is_remote_frame = frame.is_remote_frame;
    if (!frame.is_remote_frame)
        std::memcpy(native.data, frame.data, frame.dlc);
    return enqueue(native);
}

bool CanDevice::is_ready() const
{
    return handle_ != nullptr && HAL_CAN_GetState(handle_) == HAL_CAN_STATE_LISTENING;
}

bool CanDevice::register_classic_rx_callback(ClassicCan::RxCallback callback, void *context)
{
    const auto mask = __get_PRIMASK();
    __disable_irq();
    const bool registered = classic_callbacks_.add(callback, context);
    __set_PRIMASK(mask);
    return registered;
}

ClassicCan::TxResult CanDevice::enqueue(const Frame &frame)
{
    if (HAL_CAN_GetTxMailboxesFreeLevel(handle_) == 0)
        return ClassicCan::TxResult::QueueFull;

    CAN_TxHeaderTypeDef tx_header;
    tx_header.DLC = frame.dlc;
    tx_header.IDE = frame.is_extended_id ? CAN_ID_EXT : CAN_ID_STD;
    tx_header.RTR = frame.is_remote_frame ? CAN_RTR_REMOTE : CAN_RTR_DATA;
    // HAL selects a mailbox and writes this output; frame.mailbox is not an input selector.
    uint32_t temp_mailbox = 0;

    if (frame.is_extended_id)
    {
        tx_header.ExtId = frame.id;
        tx_header.StdId = 0;
    }
    else
    {
        tx_header.StdId = frame.id;
        tx_header.ExtId = 0;
    }

    tx_header.TransmitGlobalTime = DISABLE;

    return HAL_CAN_AddTxMessage(handle_, &tx_header, const_cast<uint8_t *>(frame.data), &temp_mailbox) == HAL_OK
               ? ClassicCan::TxResult::Queued
               : ClassicCan::TxResult::HardwareError;
}

bool CanDevice::receive(Frame &frame)
{
    CAN_RxHeaderTypeDef rx_header;

    if (HAL_CAN_GetRxFifoFillLevel(handle_, fifo_) == 0)
    {
        return false;
    }

    if (HAL_CAN_GetRxMessage(handle_, fifo_, &rx_header, frame.data) != HAL_OK)
    {
        return false;
    }

    // 填充Frame结构体
    frame.id = rx_header.IDE == CAN_ID_STD ? rx_header.StdId : rx_header.ExtId;
    frame.dlc = rx_header.DLC;
    frame.is_extended_id = (rx_header.IDE == CAN_ID_EXT);
    frame.is_remote_frame = (rx_header.RTR == CAN_RTR_REMOTE);

    if (!classic_callbacks_.empty())
    {
        ClassicCan::Frame classic;
        classic.id = frame.id;
        classic.dlc = frame.dlc;
        classic.is_extended_id = frame.is_extended_id;
        classic.is_remote_frame = frame.is_remote_frame;
        if (ClassicCan::valid(classic))
        {
            if (!classic.is_remote_frame)
                std::memcpy(classic.data, frame.data, classic.dlc);
            classic_callbacks_.publish(classic);
        }
    }
    // 自动触发所有注册的回调函数
    trigger_rx_callbacks(frame);

    return true;
}

CAN_HandleTypeDef *CanDevice::get_handle() const
{
    return handle_;
}

void CanDevice::configure_filter()
{
    CAN_FilterTypeDef filter;
    filter.FilterActivation = CAN_FILTER_ENABLE; // 使能过滤器
    filter.FilterBank = filter_bank_;            // 通道
    filter.FilterFIFOAssignment = fifo_;         // 缓冲器
    filter.FilterIdHigh = 0x0;                   // 高16
    filter.FilterIdLow = 0x0;                    // 低16
    filter.FilterMaskIdHigh = 0x0;               // 高16
    filter.FilterMaskIdLow = 0x0;                // 低16
    filter.FilterMode = CAN_FILTERMODE_IDMASK;   // 掩码
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.SlaveStartFilterBank = 14;

    HAL_CAN_ConfigFilter(handle_, &filter);
}

void CanDevice::register_rx_callback(RxCallback callback)
{
    if (callback != nullptr && rx_callback_count_ < MAX_RX_CALLBACKS)
    {
        rx_callbacks_[rx_callback_count_] = callback;
        rx_callback_count_++;
    }
}

void CanDevice::trigger_rx_callbacks(const Frame &frame)
{
    for (uint8_t i = 0; i < rx_callback_count_; ++i)
    {
        RxCallback callback = rx_callbacks_[i];
        if (callback)
        {
            callback(frame);
        }
    }
}

} // namespace HAL::CAN
