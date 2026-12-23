/**
 * @file referee_protocol_test.cpp
 * @brief 裁判传输层帧定界与 2026 V1.1.0 协议解码层主机单元测试。
 */

#include "communication/referee_protocol.hpp"
#include "communication/referee_transport.hpp"
#include "communication/wire_protocol.hpp"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <vector>

namespace
{
int failures = 0;

/**
 * @brief 断言测试条件并在失败时打印错误原因与累计失败数。
 * @param cond 待校验的布尔条件。
 * @param msg 断言失败时输出的问题描述字符串。
 */
void Check(bool cond, const char *msg)
{
    if (!cond)
    {
        std::fprintf(stderr, "FAIL: %s\n", msg);
        ++failures;
    }
}

/** @brief 捕获到的单帧解析结果记录。 */
struct CapturedFrame
{
    uint16_t cmd_id{};              /**< 解析出的 16 位命令 ID。 */
    std::vector<uint8_t> payload{}; /**< 拷贝保存的载荷字节。 */
    uint32_t now_ms{};              /**< 触发回调时传入的毫秒时间戳。 */
};

std::vector<CapturedFrame> captured; /**< 全局捕获帧列表。 */

/**
 * @brief 传输层单帧解析测试回调，将帧内容追加到 captured。
 * @param cmd_id 16 位裁判命令 ID。
 * @param payload 载荷数据首地址。
 * @param length 载荷字节长度。
 * @param now_ms 触发解析时的本地毫秒时间戳。
 */
void CaptureCallback(uint16_t cmd_id, const uint8_t *payload, uint16_t length, uint32_t now_ms)
{
    CapturedFrame f{};
    f.cmd_id = cmd_id;
    f.payload.assign(payload, payload + length);
    f.now_ms = now_ms;
    captured.push_back(f);
}

/** @brief 测试 Layer 1 帧编码、噪声过滤、坏 CRC 丢弃与半包/粘包恢复。 */
void TestTransportFraming()
{
    using namespace Communication;
    RefereeFrameParser parser;
    captured.clear();

    const uint8_t p1[3] = {0x11, 0x22, 0x33};
    const uint8_t p2[5] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE};
    uint8_t f1[64]{}, f2[64]{};
    const size_t n1 = RefereeTransportEncodeFrame(0x0201U, 1U, p1, sizeof(p1), f1, sizeof(f1));
    const size_t n2 = RefereeTransportEncodeFrame(0x0202U, 2U, p2, sizeof(p2), f2, sizeof(f2));
    Check(n1 == 12U && n2 == 14U, "encode frame sizes");

    // 噪声 + 坏 CRC8 伪帧头 + 坏 CRC16 帧 + 半包/粘包
    std::vector<uint8_t> stream;
    stream.push_back(0x00);
    stream.push_back(0xFF);
    stream.push_back(0xA5); // 坏 CRC8
    stream.push_back(0x01);
    stream.push_back(0x00);
    stream.push_back(0x00);
    stream.push_back(0x00);
    std::vector<uint8_t> bad16(f1, f1 + n1);
    bad16.back() ^= 0x55U;
    stream.insert(stream.end(), bad16.begin(), bad16.end());
    stream.insert(stream.end(), f1, f1 + n1);
    stream.insert(stream.end(), f2, f2 + n2);

    // 分片喂入模拟半包与粘包
    parser.Feed(stream.data(), 9U, 100U, CaptureCallback);
    Check(captured.empty(), "noise and bad frames must not emit");
    parser.Feed(stream.data() + 9U, 10U, 105U, CaptureCallback);
    parser.Feed(stream.data() + 19U, stream.size() - 19U, 110U, CaptureCallback);

    Check(captured.size() == 2U, "two valid frames decoded");
    if (captured.size() == 2U)
    {
        Check(captured[0].cmd_id == 0x0201U && captured[0].payload.size() == 3U &&
                  captured[0].payload[2] == 0x33U,
              "frame 1 payload intact");
        Check(captured[1].cmd_id == 0x0202U && captured[1].payload.size() == 5U &&
                  captured[1].payload[4] == 0xEEU,
              "frame 2 payload intact");
    }
}

/** @brief 测试 Layer 2 2026 V1.1.0 全量 A+B 档帧与雷达交互帧解码边界。 */
void TestProtocol2026Decode()
{
    using namespace Communication::RefereeProtocol;
    Sentry::RefereeCanonical c{};
    RadarForwardPacket radar{};
    bool radar_updated = false;

    // 0x0001 (11 B): game_type=4 (RMUL 3V3), game_progress=4, remain=280 s
    uint8_t p0001[11]{};
    p0001[0] = (4U << 4U) | 4U;
    Communication::WriteU16(p0001 + 1U, 280U);
    Check(DecodeFrame(0x0001U, p0001, 11U, 1000U, c, radar, radar_updated), "0x0001 ok");
    Check(c.match.game_type == 4U && c.match.game_progress == 4U && c.match.stage_remain_s == 280U &&
              c.match.timestamp == 1000U,
          "0x0001 fields");
    Check(!DecodeFrame(0x0001U, p0001, 10U, 1001U, c, radar, radar_updated), "0x0001 bad len");

    // 0x0003 在未收到 robot_id 时必须拒绝阵营判断
    uint8_t p0003[32]{};
    Check(!DecodeFrame(0x0003U, p0003, 32U, 1005U, c, radar, radar_updated),
          "0x0003 requires robot_id first");

    // 0x0201 (13 B): red sentry id=7, hp=350/400, cooling=30, limit=260, power=100, chassis+shooter on
    uint8_t p0201[13]{};
    p0201[0] = 7U;
    p0201[1] = 1U;
    Communication::WriteU16(p0201 + 2U, 350U);
    Communication::WriteU16(p0201 + 4U, 400U);
    Communication::WriteU16(p0201 + 6U, 30U);
    Communication::WriteU16(p0201 + 8U, 260U);
    Communication::WriteU16(p0201 + 10U, 100U);
    p0201[12] = (1U << 0U) | (1U << 1U) | (1U << 2U);
    Check(DecodeFrame(0x0201U, p0201, 13U, 1100U, c, radar, radar_updated), "0x0201 ok");
    Check(!DecodeFrame(0x0201U, p0201, 17U, 1101U, c, radar, radar_updated),
          "0x0201 rejects 2027 17B len");
    Check(c.vitals.robot_id == 7U && c.vitals.hp == 350U && c.vitals.max_hp == 400U &&
              c.vitals.chassis_power_limit_w == 100U && c.vitals.power_chassis_on &&
              c.vitals.power_shooter_on && c.shooter_limits.cooling_rate_17mm == 30U &&
              c.shooter_limits.heat_limit_17mm == 260U && c.vitals.seq == 1U,
          "0x0201 fields");

    // 0x0202 (14 B): buffer=45, heat17=120; 不得刷新 vitals.timestamp
    uint8_t p0202[14]{};
    Communication::WriteU16(p0202 + 8U, 45U);
    Communication::WriteU16(p0202 + 10U, 120U);
    Check(DecodeFrame(0x0202U, p0202, 14U, 1200U, c, radar, radar_updated), "0x0202 ok");
    Check(c.power_heat.buffer_energy_j == 45U && c.power_heat.heat_17mm == 120U &&
              c.power_heat.timestamp == 1200U && c.vitals.timestamp == 1100U,
          "0x0202 must not refresh vitals timestamp");

    // 0x0208 (6 B): ammo17=250, gold=120
    uint8_t p0208[6]{};
    Communication::WriteU16(p0208 + 0U, 250U);
    Communication::WriteU16(p0208 + 4U, 120U);
    Check(DecodeFrame(0x0208U, p0208, 6U, 1250U, c, radar, radar_updated), "0x0208 ok");
    Check(c.ammo.valid && c.ammo.ammo_17mm == 250U && c.ammo.gold_coin == 120U, "0x0208 fields");

    // 0x0209 (5 B): bit 19 (payload[2] bit 3)
    uint8_t p0209[5]{};
    p0209[2] = (1U << 3U);
    Check(DecodeFrame(0x0209U, p0209, 5U, 1300U, c, radar, radar_updated), "0x0209 ok");
    Check(c.rfid.valid && c.rfid.in_ally_supply, "0x0209 bit19 set");
    p0209[2] = 0U;
    Check(DecodeFrame(0x0209U, p0209, 5U, 1350U, c, radar, radar_updated), "0x0209 clear");
    Check(!c.rfid.in_ally_supply, "0x0209 bit19 clear");

    // 0x0206 (1 B): reason=1 (offline) ignored, reason=0 (armor=2) & reason=5 (collision=3) recorded
    uint8_t p0206[1] = {0x10U};
    Check(DecodeFrame(0x0206U, p0206, 1U, 1400U, c, radar, radar_updated), "0x0206 ok");
    Check(c.events.last_hurt_ts == 0U && c.events.last_hurt_armor_id == 0xFFU &&
              c.events.last_hurt_reason == 0xFFU && c.events.last_hurt_seq == 0U,
          "0x0206 self-penalty ignored");
    p0206[0] = 0x02U;
    Check(DecodeFrame(0x0206U, p0206, 1U, 1450U, c, radar, radar_updated), "0x0206 armor ok");
    Check(c.events.last_hurt_ts == 1450U && c.events.last_hurt_armor_id == 2U &&
              c.events.last_hurt_reason == 0U && c.events.last_hurt_seq == 1U,
          "0x0206 armor sets ts/id/reason/seq");
    p0206[0] = 0x53U;
    Check(DecodeFrame(0x0206U, p0206, 1U, 1460U, c, radar, radar_updated), "0x0206 collision ok");
    Check(c.events.last_hurt_ts == 1460U && c.events.last_hurt_armor_id == 3U &&
              c.events.last_hurt_reason == 5U && c.events.last_hurt_seq == 2U,
          "0x0206 collision sets ts/id/reason/seq");

    // 0x0207 (7 B): bullet speed
    uint8_t p0207[7]{};
    float speed = 23.5f;
    std::memcpy(p0207 + 3U, &speed, 4U);
    Check(DecodeFrame(0x0207U, p0207, 7U, 1500U, c, radar, radar_updated), "0x0207 ok");
    Check(std::fabs(c.events.last_shot_speed_mps - 23.5f) < 1e-5f && c.events.last_shot_ts == 1500U,
          "0x0207 speed stored");
    float bad_speed = std::numeric_limits<float>::quiet_NaN();
    std::memcpy(p0207 + 3U, &bad_speed, 4U);
    Check(DecodeFrame(0x0207U, p0207, 7U, 1510U, c, radar, radar_updated), "0x0207 nan handled");
    Check(std::fabs(c.events.last_shot_speed_mps - 23.5f) < 1e-5f, "0x0207 nan ignored");

    // 0x0003 (32 B): red (id=7) vs blue
    Communication::WriteU16(p0003 + 0U, 200U);  // R1
    Communication::WriteU16(p0003 + 10U, 350U); // R7
    Communication::WriteU16(p0003 + 16U, 100U); // B1
    Communication::WriteU16(p0003 + 26U, 0U);   // B7 dead
    Check(DecodeFrame(0x0003U, p0003, 32U, 1600U, c, radar, radar_updated), "0x0003 ok");
    Check(c.situation.hp_summary_valid && !c.situation.ctrl_deg_valid &&
              c.situation.ally_total_hp == 550U && c.situation.ally_alive_cnt == 2U &&
              c.situation.enemy_total_hp == 100U && c.situation.enemy_alive_cnt == 1U,
          "0x0003 red team summary");

    // 0x0101 (4 B)
    uint8_t p0101[4]{};
    Check(DecodeFrame(0x0101U, p0101, 4U, 1650U, c, radar, radar_updated), "0x0101 ok");
    Check(!c.situation.zones_valid, "2026 0x0101 keeps zones_valid false");

    // 0x0104 (3 B): yellow for self (id=7), red for enemy ignored, red for self latches ejected
    uint8_t p0104[3] = {2U, 7U, 1U};
    Check(DecodeFrame(0x0104U, p0104, 3U, 1700U, c, radar, radar_updated), "0x0104 yellow ok");
    Check(c.events.yellow_card_ts == 1700U && !c.events.red_card_ejected, "0x0104 yellow sets ts");
    p0104[0] = 3U;
    p0104[1] = 107U; // 敌方红牌
    Check(DecodeFrame(0x0104U, p0104, 3U, 1750U, c, radar, radar_updated), "0x0104 other red");
    Check(!c.events.red_card_ejected, "other robot red card ignored");
    p0104[1] = 7U; // 己方红牌
    Check(DecodeFrame(0x0104U, p0104, 3U, 1800U, c, radar, radar_updated), "0x0104 self red");
    Check(c.events.red_card_ejected, "self red card sets ejected");

    // 0x0301 / 0x02A0 radar target
    uint8_t p0301[22]{};
    Communication::WriteU16(p0301 + 0U, 0x02A0U);
    Communication::WriteU16(p0301 + 2U, 9U);
    Communication::WriteU16(p0301 + 4U, 7U);
    p0301[6] = 1U;  // version
    p0301[7] = 1U;  // msg_type
    p0301[16] = 80U; // confidence
    Check(DecodeFrame(0x0301U, p0301, 22U, 1850U, c, radar, radar_updated), "0x0301 radar ok");
    Check(radar_updated && radar.sender_id == 9U && radar.receiver_id == 7U,
          "0x0301 radar fields");
}
} // namespace

/**
 * @brief 主机测试入口，依次执行传输层与协议层测试用例。
 * @return 全部通过返回 0，否则返回 1。
 */
int main()
{
    TestTransportFraming();
    TestProtocol2026Decode();
    if (failures != 0)
    {
        std::fprintf(stderr, "referee_protocol_test FAILED (%d failures)\n", failures);
        return 1;
    }
    std::printf("referee_protocol_test PASS\n");
    return 0;
}
