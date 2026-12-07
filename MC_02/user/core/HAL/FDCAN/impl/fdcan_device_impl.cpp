#include "fdcan_device_impl.hpp"
#include <cstring>

namespace HAL::FDCAN
{

// 根据接收FIFO选择过滤器的分配目标
static uint32_t fifo_to_filter_config(uint32_t fifo)
{
    return (fifo == FDCAN_RX_FIFO1) ? FDCAN_FILTER_TO_RXFIFO1 : FDCAN_FILTER_TO_RXFIFO0;
}

// 根据接收FIFO选择非匹配帧的接收FIFO
static uint32_t fifo_to_accept_config(uint32_t fifo)
{
    return (fifo == FDCAN_RX_FIFO1) ? FDCAN_ACCEPT_IN_RX_FIFO1 : FDCAN_ACCEPT_IN_RX_FIFO0;
}

// 根据接收FIFO选择新消息中断
static uint32_t fifo_to_notification(uint32_t fifo)
{
    return (fifo == FDCAN_RX_FIFO1) ? FDCAN_IT_RX_FIFO1_NEW_MESSAGE : FDCAN_IT_RX_FIFO0_NEW_MESSAGE;
}

// FdcanDevice实现
FdcanDevice::FdcanDevice(FDCAN_HandleTypeDef *handle, uint32_t filter_index, uint32_t fifo)
    : handle_(handle), filter_index_(filter_index), fifo_(fifo)
{
}

void FdcanDevice::init()
{
    if (!active_)
    {
        configured_ = configure_filter();
    }
}

bool FdcanDevice::start()
{
    if (active_)
    {
        return true;
    }
    if (!configured_ || HAL_FDCAN_Start(handle_) != HAL_OK)
    {
        return false;
    }

    active_ = true;
    if (HAL_FDCAN_ActivateNotification(handle_, fifo_to_notification(fifo_), 0) == HAL_OK)
    {
        return true;
    }

    active_ = false;
    HAL_FDCAN_Stop(handle_);
    return false;
}

bool FdcanDevice::send(const Frame &frame)
{
    const uint32_t max_id = frame.is_extended_id ? 0x1FFFFFFFU : 0x7FFU;
    if (!active_ || frame.dlc > sizeof(frame.data) || frame.id > max_id || frame.mailbox > 0xFFU)
    {
        return false;
    }

    FDCAN_TxHeaderTypeDef tx_header{};
    tx_header.Identifier = frame.id;
    tx_header.IdType = frame.is_extended_id ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID;
    tx_header.TxFrameType = frame.is_remote_frame ? FDCAN_REMOTE_FRAME : FDCAN_DATA_FRAME;
    tx_header.DataLength = IFdcanDevice::to_dlc_code(frame.dlc);
    tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx_header.BitRateSwitch = FDCAN_BRS_OFF;
    tx_header.FDFormat = FDCAN_CLASSIC_CAN;
    tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    tx_header.MessageMarker = static_cast<uint8_t>(frame.mailbox);

    return HAL_FDCAN_AddMessageToTxFifoQ(handle_, &tx_header, frame.data) == HAL_OK;
}

bool FdcanDevice::receive(Frame &frame)
{
    return receive_one(frame) == RxResult::Accepted;
}

FdcanDevice::RxResult FdcanDevice::receive_one(Frame &frame)
{
    if (!active_ || HAL_FDCAN_GetRxFifoFillLevel(handle_, fifo_) == 0)
    {
        return RxResult::EmptyOrError;
    }

    FDCAN_RxHeaderTypeDef header{};
    // HAL 按 DLC 写入最多 64 字节，读取成功后才能验证帧是否属于 Classic CAN。
    alignas(uint32_t) uint8_t payload[64];
    if (HAL_FDCAN_GetRxMessage(handle_, fifo_, &header, payload) != HAL_OK)
    {
        return RxResult::EmptyOrError;
    }

    const bool extended = header.IdType == FDCAN_EXTENDED_ID;
    const bool remote = header.RxFrameType == FDCAN_REMOTE_FRAME;
    if (header.FDFormat != FDCAN_CLASSIC_CAN || header.BitRateSwitch != FDCAN_BRS_OFF ||
        header.DataLength > FDCAN_DLC_BYTES_8 ||
        (!extended && header.IdType != FDCAN_STANDARD_ID) ||
        (!remote && header.RxFrameType != FDCAN_DATA_FRAME) ||
        header.Identifier > (extended ? 0x1FFFFFFFU : 0x7FFU))
    {
        return RxResult::Rejected;
    }

    frame = {};
    frame.id = header.Identifier;
    // 此版 H7 HAL 返回未移位的 DLC 编码，Classic 范围内等同字节数。
    frame.dlc = static_cast<uint8_t>(header.DataLength);
    frame.is_extended_id = extended;
    frame.is_remote_frame = remote;
    if (!remote)
    {
        std::memcpy(frame.data, payload, frame.dlc);
    }
    trigger_rx_callbacks(frame);
    return RxResult::Accepted;
}

FDCAN_HandleTypeDef *FdcanDevice::get_handle() const
{
    return handle_;
}

bool FdcanDevice::configure_filter()
{
    if (handle_ == nullptr || filter_index_ >= handle_->Init.StdFiltersNbr)
    {
        return false;
    }

    FDCAN_FilterTypeDef filter{};
    filter.IdType = FDCAN_STANDARD_ID;                  // 标准帧
    filter.FilterIndex = filter_index_;                 // 过滤器序号
    filter.FilterType = FDCAN_FILTER_MASK;              // 掩码模式
    filter.FilterConfig = fifo_to_filter_config(fifo_); // 匹配后存入的FIFO
    filter.FilterID1 = 0x0;                             // 掩码为0，接收所有ID
    filter.FilterID2 = 0x0;

    if (HAL_FDCAN_ConfigFilter(handle_, &filter) != HAL_OK)
    {
        return false;
    }

    // 非匹配帧同样存入接收FIFO，远程帧直接拒收
    return HAL_FDCAN_ConfigGlobalFilter(handle_,
                                 fifo_to_accept_config(fifo_),
                                 fifo_to_accept_config(fifo_),
                                 FDCAN_REJECT_REMOTE,
                                 FDCAN_REJECT_REMOTE) == HAL_OK;
}

bool FdcanDevice::register_rx_callback(RxCallback callback)
{
    if (handle_ != nullptr && !active_ && callback && rx_callbacks_.size() < 4)
    {
        rx_callbacks_.push_back(callback);
        return true;
    }
    return false;
}

void FdcanDevice::trigger_rx_callbacks(const Frame &frame)
{
    for (auto &callback : rx_callbacks_)
    {
        if (callback)
        {
            callback(frame);
        }
    }
}

} // namespace HAL::FDCAN
