#include "referee_communication.hpp"
#include "robot_data.hpp"
#include "wire_protocol.hpp"
#include <cstring>
namespace Communication
{
namespace
{
uint8_t frame[256]{};
size_t size = 0;
Sentry::RefereeData referee;
Sentry::RefereeMatchData referee_match;
// 校验帧头 CRC8 和整帧 CRC16 后，仅发布交接文档要求的命令 ID。
void Parse()
{
    while (size)
    {
        if (frame[0] != 0xa5)
        {
            --size;
            memmove(frame, frame + 1, size);
            continue;
        }
        if (size < 5)
            return;
        const size_t length = ReadU16(frame + 1), total = length + 9;
        if (Crc8(frame, 4) != frame[4] || total > sizeof(frame))
        {
            --size;
            memmove(frame, frame + 1, size);
            continue;
        }
        if (size < total)
            return;
        if (ReadU16(frame + total - 2) != Crc16Reflected(frame, total - 2, 0x8408))
        {
            --size;
            memmove(frame, frame + 1, size);
            continue;
        }
        const auto id = ReadU16(frame + 5);
        const auto *data = frame + 7;
        const uint32_t now = HAL_GetTick();
        const uint32_t stamp = now != 0U ? now : UINT32_MAX;
        ++referee.rx_frame_count;
        referee.last_cmd_id = id;
        referee.last_cmd_len = uint16_t(length);
        bool changed = false;
        if (id == 0x0001 && length == 11U && (data[0] >> 4U) <= 5U)
        {
            referee_match.phase = data[0] >> 4U;
            referee_match.phase_timestamp = stamp;
            sentry_data.referee_match.publish(referee_match);
        }
        if (id == 0x0209 && length == 5U)
        {
            // 0x0209 第一段 bit 19 为己方补给区。
            referee_match.in_supply_zone = (data[2] & (1U << 3U)) != 0U;
            referee_match.supply_timestamp = stamp;
            sentry_data.referee_match.publish(referee_match);
        }
        // 固定 2026 V1.1.0 的 13 B 0201，不按长度猜测旧布局。
        if (id == 0x0201 && length == sizeof(referee.status))
        {
            memcpy(&referee.status, data, sizeof(referee.status));
            referee_match.hp = referee.status.current_HP;
            referee_match.drive_power_enabled = referee.status.power_management_chassis_output != 0U;
            referee_match.hp_timestamp = stamp;
            sentry_data.referee_match.publish(referee_match);
            ++referee.robot_status_count;
            changed = true;
        }
        if (id == 0x0202 && length == sizeof(referee.power))
        {
            memcpy(&referee.power, data, length);
            ++referee.power_heat_count;
            changed = true;
        }
        if (changed)
        {
            referee.timestamp = stamp;
            referee.is_online = true;
            sentry_data.referee.publish(referee);
        }
        // 0x0301/0x02A0 携带雷达单目标数据。
        if (id == 0x0301 && length == 22 && ReadU16(data) == 0x02a0)
        {
            Sentry::RefereeRadarTarget radar{};
            memcpy(&radar.target, data + 6, 16);
            if (radar.target.version == 1 && radar.target.msg_type == 1 &&
                radar.target.confidence <= 100)
            {
                radar.sender_id = ReadU16(data + 2);
                radar.receiver_id = ReadU16(data + 4);
                radar.timestamp = now;
                radar.rx_count = sentry_data.radar.read().rx_count + 1;
                sentry_data.radar.publish(radar);
            }
        }
        size -= total;
        memmove(frame, frame + total, size);
    }
}
} // namespace
void RefereeResetRx()
{
    size = 0;
}
void RefereeReceive(const uint8_t *bytes, uint16_t count)
{
    for (uint16_t i = 0; i < count; ++i)
    {
        if (size == sizeof(frame))
            size = 0;
        frame[size++] = bytes[i];
        Parse();
    }
}
} // namespace Communication
