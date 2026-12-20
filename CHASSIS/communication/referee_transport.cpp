/**
 * @file referee_transport.cpp
 * @brief 协议无关的裁判系统串口传输与帧定界层实现（Layer 1）。
 */

#include "referee_transport.hpp"
#include "wire_protocol.hpp"
#include <cstring>

#if defined(__ARM_ARCH)
#include "cmsis_compiler.h"
#endif

namespace Communication
{

volatile RefereeTransportStats referee_transport_stats{};

namespace
{
constexpr uint16_t kRingSize = 512U; /**< 中断到任务的接收环形缓冲大小（必须为 2 的幂）。 */
static_assert((kRingSize & (kRingSize - 1U)) == 0U, "Referee ring size must be power of two");

uint8_t rx_ring[kRingSize]{};         /**< 接收环形缓冲区。 */
volatile uint16_t ring_head = 0U;     /**< 中断写指针（仅 ISR 更新）。 */
volatile uint16_t ring_tail = 0U;     /**< 任务读指针（仅任务上下文更新）。 */
volatile bool ring_overflow = false;  /**< 环形缓冲溢出标记。 */
volatile bool rx_reset_pending = false; /**< 延迟到任务上下文执行的复位请求标记。 */
RefereeFrameParser parser{};          /**< 任务上下文持有的帧定界器实例。 */

/** @brief 嵌入式 ARM 目标下插入数据内存屏障，保证指针发布前数据已落内存。 */
inline void MemoryBarrier()
{
#if defined(__ARM_ARCH)
    __DMB();
#endif
}

/**
 * @brief 写入裁判帧头 5 字节（SOF + length + seq + CRC8）。
 * @param out 目标缓冲区首地址（至少 5 字节）。
 * @param length 载荷长度（字节）。
 * @param seq 帧序号（0..255）。
 */
inline void WriteHeader(uint8_t *out, uint16_t length, uint8_t seq)
{
    out[0] = 0xA5U;
    WriteU16(out + 1U, length);
    out[3] = seq;
    out[4] = Crc8(out, 4U);
}
} // namespace

void RefereeFrameParser::Reset()
{
    size_ = 0U;
}

/**
 * @brief 从滑窗首部尝试同步帧头、校验 CRC8/CRC16 并消费合法完整帧。
 * @param now_ms 当前本地毫秒时间戳，透传给回调。
 * @param on_frame 合法帧回调；为 nullptr 时仅更新计数并消费字节。
 */
void RefereeFrameParser::Parse(uint32_t now_ms, RefereeFrameCallback on_frame)
{
    while (size_ != 0U)
    {
        if (buffer_[0] != 0xA5U)
        {
            --size_;
            std::memmove(buffer_, buffer_ + 1U, size_);
            continue;
        }
        if (size_ < 5U)
            return;

        const size_t length = ReadU16(buffer_ + 1U);
        const size_t total = length + 9U;
        if (Crc8(buffer_, 4U) != buffer_[4] || total > sizeof(buffer_))
        {
            ++referee_transport_stats.rx_crc8_errors;
            --size_;
            std::memmove(buffer_, buffer_ + 1U, size_);
            continue;
        }
        if (size_ < total)
            return;

        if (ReadU16(buffer_ + total - 2U) != Crc16Reflected(buffer_, total - 2U, 0x8408U))
        {
            ++referee_transport_stats.rx_crc16_errors;
            --size_;
            std::memmove(buffer_, buffer_ + 1U, size_);
            continue;
        }

        const uint16_t cmd_id = ReadU16(buffer_ + 5U);
        ++referee_transport_stats.rx_frames;
        if (on_frame != nullptr)
            on_frame(cmd_id, buffer_ + 7U, static_cast<uint16_t>(length), now_ms);

        size_ -= total;
        if (size_ != 0U)
            std::memmove(buffer_, buffer_ + total, size_);
    }
}

void RefereeFrameParser::Feed(const uint8_t *bytes, size_t count, uint32_t now_ms,
                              RefereeFrameCallback on_frame)
{
    if (bytes == nullptr || count == 0U)
        return;
    for (size_t i = 0U; i < count; ++i)
    {
        if (size_ == sizeof(buffer_))
        {
            --size_;
            std::memmove(buffer_, buffer_ + 1U, size_);
        }
        buffer_[size_++] = bytes[i];
        Parse(now_ms, on_frame);
    }
}

void RefereeTransportResetRx()
{
    rx_reset_pending = true;
}

void RefereeTransportPushFromISR(const uint8_t *bytes, uint16_t count)
{
    if (bytes == nullptr || count == 0U || rx_reset_pending)
        return;

    uint16_t head = ring_head;
    const uint16_t tail = ring_tail;
    for (uint16_t i = 0U; i < count; ++i)
    {
        const uint16_t next = static_cast<uint16_t>((head + 1U) & (kRingSize - 1U));
        if (next == tail)
        {
            ring_overflow = true;
            break;
        }
        rx_ring[head] = bytes[i];
        head = next;
    }
    MemoryBarrier();
    ring_head = head;
}

void RefereeTransportDrain(uint32_t now_ms, RefereeFrameCallback on_frame)
{
    if (rx_reset_pending)
    {
        ring_tail = ring_head;
        ring_overflow = false;
        rx_reset_pending = false;
        parser.Reset();
        return;
    }
    if (ring_overflow)
    {
        ring_tail = ring_head;
        ring_overflow = false;
        ++referee_transport_stats.rx_overruns;
        parser.Reset();
        return;
    }

    uint8_t local[kRingSize];
    uint16_t count = 0U;
    uint16_t tail = ring_tail;
    const uint16_t head = ring_head;
    MemoryBarrier();
    while (tail != head && count < kRingSize)
    {
        local[count++] = rx_ring[tail];
        tail = static_cast<uint16_t>((tail + 1U) & (kRingSize - 1U));
    }
    ring_tail = tail;

    if (count != 0U)
        parser.Feed(local, count, now_ms, on_frame);
}

size_t RefereeTransportEncodeFrame(uint16_t cmd_id, uint8_t seq, const uint8_t *payload,
                                   uint16_t length, uint8_t *out, size_t capacity)
{
    const size_t total = static_cast<size_t>(length) + 9U;
    if (out == nullptr || capacity < total || (length > 0U && payload == nullptr))
        return 0U;

    WriteHeader(out, length, seq);
    WriteU16(out + 5U, cmd_id);
    if (length > 0U)
        std::memcpy(out + 7U, payload, length);
    WriteU16(out + 7U + length, Crc16Reflected(out, 7U + length, 0x8408U));
    return total;
}

} // namespace Communication
