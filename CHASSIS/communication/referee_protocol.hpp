#pragma once

#include "../../shared/decision/referee_canonical.hpp"
#include <cstdint>

namespace Communication::RefereeProtocol
{

/** @brief 协议无关的雷达单目标转发载荷（对应 0x0301/0x02A0），不依赖 HAL 头文件。 */
struct RadarForwardPacket
{
    uint8_t target_bytes[16]{};
    uint16_t sender_id{0U};
    uint16_t receiver_id{0U};
    uint32_t timestamp{0U};
};

/**
 * @brief 将单帧裁判载荷解码到协议无关模型 Sentry::RefereeCanonical。
 *        当前实现为 2026 V1.1.0；后续升级协议时直接就地替换 referee_protocol.cpp。
 */
bool DecodeFrame(uint16_t cmd_id, const uint8_t *payload, uint16_t length, uint32_t now_ms,
                 Sentry::RefereeCanonical &canonical, RadarForwardPacket &radar_out,
                 bool &radar_updated);

} // namespace Communication::RefereeProtocol
