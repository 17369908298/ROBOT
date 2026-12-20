/**
 * @file referee_protocol.hpp
 * @brief 裁判系统协议解码层接口（Layer 2，单一实现文件）。
 *
 * 当前实现为 RoboMaster 2026 V1.1.0；未来升级到新协议版本时，
 * 无需新增文件或切换开关，直接就地替换 referee_protocol.cpp 即可。
 */

#pragma once

#include "../../shared/decision/referee_canonical.hpp"
#include <cstdint>

namespace Communication::RefereeProtocol
{

/** @brief 协议无关的雷达单目标转发载荷（对应 0x0301/0x02A0），不依赖 HAL 头文件。 */
struct RadarForwardPacket
{
    uint8_t target_bytes[16]{}; /**< 雷达单目标固定 16 字节载荷镜像。 */
    uint16_t sender_id{0U};     /**< 交互数据发送方 ID。 */
    uint16_t receiver_id{0U};   /**< 交互数据接收方 ID。 */
    uint32_t timestamp{0U};     /**< 接收该雷达目标的本地毫秒时间戳。 */
};

/**
 * @brief 将单帧裁判载荷解码到协议无关模型 Sentry::RefereeCanonical。
 * @param cmd_id 帧定界层校验通过的 16 位命令 ID。
 * @param payload 载荷数据区首地址。
 * @param length 载荷字节长度。
 * @param now_ms 当前底盘本地毫秒时间戳。
 * @param canonical 输出参数，按命中的 cmd_id 原地更新对应子结构及其独立时间戳。
 * @param radar_out 输出参数，当收到合法 0x0301/0x02A0 雷达目标时填充。
 * @param radar_updated 输出参数，本次调用若更新了 radar_out 则置 true，否则置 false。
 * @return 帧被识别且长度/内容校验通过时返回 true；未知帧或非法载荷返回 false。
 */
bool DecodeFrame(uint16_t cmd_id, const uint8_t *payload, uint16_t length, uint32_t now_ms,
                 Sentry::RefereeCanonical &canonical, RadarForwardPacket &radar_out,
                 bool &radar_updated);

} // namespace Communication::RefereeProtocol
