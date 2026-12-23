/**
 * @file referee_transport.hpp
 * @brief 协议无关的裁判系统串口传输与帧定界层接口（Layer 1）。
 *
 * 仅负责字节环形缓冲、0xA5 帧头同步与 CRC8/CRC16 校验，不包含任何具体
 * 裁判命令 ID 或业务字段定义，跨赛季长期保持稳定。
 */

#pragma once

#include <cstddef>
#include <cstdint>

namespace Communication
{

/**
 * @brief 协议无关的裁判完整帧回调类型。
 * @param cmd_id 校验通过后的 16 位命令 ID。
 * @param payload 载荷数据区首地址（不含帧头、命令 ID 与 CRC16）。
 * @param length 载荷字节长度。
 * @param now_ms 执行排空解析时的本地毫秒时间戳。
 */
using RefereeFrameCallback = void (*)(uint16_t cmd_id, const uint8_t *payload, uint16_t length,
                                      uint32_t now_ms);

/** @brief 裁判传输层统计计数器，仅反映帧定界与校验健康度。 */
struct RefereeTransportStats
{
    uint32_t rx_frames{0U};       /**< 成功通过 CRC8 与 CRC16 校验的接收帧总数。 */
    uint32_t rx_crc8_errors{0U};  /**< 帧头 CRC8 校验失败或长度越界丢弃次数。 */
    uint32_t rx_crc16_errors{0U}; /**< 整帧 CRC16 校验失败丢弃次数。 */
    uint32_t rx_overruns{0U};     /**< 中断环形缓冲区溢出复位次数。 */
    uint32_t tx_frames{0U};       /**< 发送成功帧计数（预留给通用发送驱动）。 */
    uint32_t tx_failures{0U};     /**< 发送失败帧计数（预留给通用发送驱动）。 */
};

extern volatile RefereeTransportStats referee_transport_stats; /**< 全局传输层统计实例。 */

/** @brief 请求清空接收环形缓冲与帧解析器状态（可在 UART 错误恢复中断中调用）。 */
void RefereeTransportResetRx();

/**
 * @brief 中断上下文 O(1) 字节入环接口。
 *
 * 仅执行字节搬运与写指针更新，不在中断内做帧同步、CRC 或 memmove。
 * @param bytes 本次 DMA 接收缓冲区首地址。
 * @param count 本次收到的有效字节数。
 */
void RefereeTransportPushFromISR(const uint8_t *bytes, uint16_t count);

/**
 * @brief 任务上下文排空环形缓冲并完成 0xA5 帧定界与 CRC8/CRC16 校验。
 * @param now_ms 当前底盘本地毫秒时间戳，透传给帧回调。
 * @param on_frame 每解析出一帧完整合法数据后触发的回调函数指针；可为 nullptr。
 */
void RefereeTransportDrain(uint32_t now_ms, RefereeFrameCallback on_frame);

/**
 * @brief 按裁判系统通用帧格式打包发送缓冲区（帧头+CRC8+cmd_id+payload+CRC16）。
 * @param cmd_id 16 位命令 ID。
 * @param seq 帧序号（0..255）。
 * @param payload 待发送载荷首地址；当 length 为 0 时允许为 nullptr。
 * @param length 待发送载荷字节长度。
 * @param out 输出缓冲区首地址。
 * @param capacity 输出缓冲区容量（字节），至少需为 length + 9。
 * @return 打包后的总帧字节数；参数非法或容量不足时返回 0。
 */
size_t RefereeTransportEncodeFrame(uint16_t cmd_id, uint8_t seq, const uint8_t *payload,
                                   uint16_t length, uint8_t *out, size_t capacity);

/** @brief 协议无关的字节流帧定界器，供任务层与主机单元测试复用。 */
class RefereeFrameParser
{
  public:
    /** @brief 清空内部滑窗缓存，回到帧头搜索态。 */
    void Reset();

    /**
     * @brief 向定界器喂入一段原始字节流并尽可能解析出全部合法帧。
     * @param bytes 输入字节数组首地址。
     * @param count 输入字节数。
     * @param now_ms 当前本地毫秒时间戳，透传给回调。
     * @param on_frame 每解析出一帧合法数据后的回调函数指针。
     */
    void Feed(const uint8_t *bytes, size_t count, uint32_t now_ms, RefereeFrameCallback on_frame);

  private:
    static constexpr size_t kMaxFrameSize = 256U; /**< 单帧滑窗缓存最大容量（字节）。 */
    uint8_t buffer_[kMaxFrameSize]{};             /**< 帧拼接滑窗缓冲区。 */
    size_t size_{0U};                             /**< 当前滑窗中已积累的字节数。 */

    void Parse(uint32_t now_ms, RefereeFrameCallback on_frame);
};

} // namespace Communication
