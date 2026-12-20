#pragma once

#include <cstddef>
#include <cstdint>

namespace Communication
{

/** @brief 协议无关的裁判帧回调：(cmd_id, payload, length, now_ms)。 */
using RefereeFrameCallback = void (*)(uint16_t cmd_id, const uint8_t *payload, uint16_t length,
                                      uint32_t now_ms);

/** @brief 传输层统计信息，仅反映字节定界与校验健康度。 */
struct RefereeTransportStats
{
    uint32_t rx_frames{0U};
    uint32_t rx_crc8_errors{0U};
    uint32_t rx_crc16_errors{0U};
    uint32_t rx_overruns{0U};
    uint32_t tx_frames{0U};
    uint32_t tx_failures{0U};
};

extern volatile RefereeTransportStats referee_transport_stats;

/** @brief 清空接收环形缓冲与帧解析状态（线程上下文或错误恢复时调用）。 */
void RefereeTransportResetRx();

/** @brief 中断上下文 O(1) 入环；仅搬运字节，不做帧同步、CRC 或 memmove。 */
void RefereeTransportPushFromISR(const uint8_t *bytes, uint16_t count);

/** @brief 任务上下文排空环形缓冲并完成 0xA5 同步与 CRC8/CRC16 校验。 */
void RefereeTransportDrain(uint32_t now_ms, RefereeFrameCallback on_frame);

/** @brief 打包通用裁判交互帧（帧头+CRC8+cmd_id+payload+CRC16），供发送端调用。 */
size_t RefereeTransportEncodeFrame(uint16_t cmd_id, uint8_t seq, const uint8_t *payload,
                                   uint16_t length, uint8_t *out, size_t capacity);

/** @brief 协议无关的帧定界器，供任务层与主机单元测试复用。 */
class RefereeFrameParser
{
  public:
    void Reset();
    void Feed(const uint8_t *bytes, size_t count, uint32_t now_ms, RefereeFrameCallback on_frame);

  private:
    static constexpr size_t kMaxFrameSize = 256U;
    uint8_t buffer_[kMaxFrameSize]{};
    size_t size_{0U};

    void Parse(uint32_t now_ms, RefereeFrameCallback on_frame);
};

} // namespace Communication
