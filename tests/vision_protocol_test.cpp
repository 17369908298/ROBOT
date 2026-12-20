#include "communication/vision_protocol.hpp"
#include "communication/host_communication.hpp"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>

namespace
{
int failures = 0;

void Check(bool cond, const char *msg)
{
    if (!cond)
    {
        std::fprintf(stderr, "FAIL: %s\n", msg);
        ++failures;
    }
}

void PrintHex(const char *label, const uint8_t *data, size_t size)
{
    std::printf("%s (%zu B):", label, size);
    for (size_t i = 0; i < size; ++i)
        std::printf(" %02X", data[i]);
    std::printf("\n");
}

bool Near(float a, float b, float eps = 1e-6f)
{
    return std::fabs(a - b) <= eps;
}

void TestVisionA()
{
    using namespace Communication;

    // Golden Vector A1: 正负混合非零，全字段有效（status = 0x07），含高位保留位测试（应被清零）
    VisionAPayload in1{};
    in1.mcu_tx_ms = 0x12345678U;
    in1.mode = 1U;
    in1.status = 0xFFU; // 高 5 位保留位在编码时必须强制清零 -> 0x07
    in1.small_q[0] = 0.8660254f;
    in1.small_q[1] = -0.25f;
    in1.small_q[2] = 0.35355338f;
    in1.small_q[3] = -0.25f;
    in1.yaw = -1.2345f;
    in1.yaw_vel = 2.5f;
    in1.pitch = 0.3125f;
    in1.pitch_vel = -0.75f;
    in1.bullet_speed = 20.0f;

    uint8_t raw1[kVisionAFrameSize]{};
    EncodeVisionAFrame(in1, raw1);
    PrintHex("GOLDEN_A1", raw1, sizeof(raw1));

    Check(raw1[0] == 0x52U && raw1[1] == 0x4DU && raw1[2] == 0x01U, "A1 header/type");
    Check(raw1[8] == 0x07U, "A1 reserved status bits masked to 0");

    VisionAPayload out1{};
    Check(DecodeVisionAFrame(raw1, out1), "A1 decode ok");
    Check(out1.mcu_tx_ms == in1.mcu_tx_ms, "A1 mcu_tx_ms");
    Check(out1.mode == in1.mode && out1.status == 0x07U, "A1 mode/status");
    for (int i = 0; i < 4; ++i)
        Check(Near(out1.small_q[i], in1.small_q[i]), "A1 small_q");
    Check(Near(out1.yaw, in1.yaw) && Near(out1.yaw_vel, in1.yaw_vel), "A1 yaw/yaw_vel");
    Check(Near(out1.pitch, in1.pitch) && Near(out1.pitch_vel, in1.pitch_vel), "A1 pitch/pitch_vel");
    Check(Near(out1.bullet_speed, in1.bullet_speed), "A1 bullet_speed");

    // 确认 Watch 镜像结构体按 1 字节对齐后的每个字段与显式打包字节流完全一致
    HostVisionAUplinkFrame mirror1{};
    std::memcpy(&mirror1, raw1, sizeof(mirror1));
    Check(mirror1.header[0] == 'R' && mirror1.header[1] == 'M' && mirror1.type == 1U, "A1 mirror head");
    Check(mirror1.mcu_tx_ms == in1.mcu_tx_ms && mirror1.status == 0x07U, "A1 mirror meta");
    Check(Near(mirror1.bullet_speed_mps, 20.0f), "A1 mirror bullet_speed");

    // Golden Vector A2: 大时间值（测试 uint32 无符号回绕前）+ 正负反向非零 + 仅弹速/姿态混合状态
    VisionAPayload in2{};
    in2.mcu_tx_ms = 0xFFFFFFF0U;
    in2.mode = 0U;
    in2.status = kVisionAStatusSmallQ | kVisionAStatusSmallPose | kVisionAStatusBulletSpeed;
    in2.small_q[0] = 0.5f;
    in2.small_q[1] = 0.5f;
    in2.small_q[2] = -0.5f;
    in2.small_q[3] = 0.5f;
    in2.yaw = 2.75f;
    in2.yaw_vel = -3.125f;
    in2.pitch = -0.25f;
    in2.pitch_vel = 1.5f;
    in2.bullet_speed = 23.5f;

    uint8_t raw2[kVisionAFrameSize]{};
    EncodeVisionAFrame(in2, raw2);
    PrintHex("GOLDEN_A2", raw2, sizeof(raw2));

    VisionAPayload out2{};
    Check(DecodeVisionAFrame(raw2, out2), "A2 decode ok");
    Check(out2.mcu_tx_ms == in2.mcu_tx_ms, "A2 mcu_tx_ms");
    Check(Near(out2.yaw, in2.yaw) && Near(out2.bullet_speed, in2.bullet_speed), "A2 values");

    // 坏 CRC 拒绝
    raw2[10] ^= 0x01U;
    Check(!DecodeVisionAFrame(raw2, out2), "A2 corrupted byte rejected");
}

void TestVisionB()
{
    using namespace Communication;

    // Golden Vector B1: 正负混合非零，两组均有效（status = 0x03），含保留位掩码检查
    VisionBPayload in1{};
    in1.mcu_tx_ms = 0x1234567AU;
    in1.status = 0xFBU; // bit2~7 应被清零 -> 0x03
    in1.big_q[0] = 0.70710677f;
    in1.big_q[1] = 0.0f;
    in1.big_q[2] = -0.70710677f;
    in1.big_q[3] = 0.0f;
    in1.big_gyro[0] = -0.125f;
    in1.big_gyro[1] = 0.25f;
    in1.big_gyro[2] = -1.5f;
    in1.big_acc[0] = 0.5f;
    in1.big_acc[1] = -0.25f;
    in1.big_acc[2] = 9.80665f;
    in1.big_yaw = -2.125f;
    in1.big_yaw_vel = 1.75f;

    uint8_t raw1[kVisionBFrameSize]{};
    EncodeVisionBFrame(in1, raw1);
    PrintHex("GOLDEN_B1", raw1, sizeof(raw1));

    Check(raw1[0] == 0x52U && raw1[1] == 0x4DU && raw1[2] == 0x02U, "B1 header/type");
    Check(raw1[7] == 0x03U, "B1 reserved status bits masked to 0");

    VisionBPayload out1{};
    Check(DecodeVisionBFrame(raw1, out1), "B1 decode ok");
    Check(out1.mcu_tx_ms == in1.mcu_tx_ms && out1.status == 0x03U, "B1 meta");
    for (int i = 0; i < 4; ++i)
        Check(Near(out1.big_q[i], in1.big_q[i]), "B1 big_q");
    for (int i = 0; i < 3; ++i)
    {
        Check(Near(out1.big_gyro[i], in1.big_gyro[i]), "B1 big_gyro");
        Check(Near(out1.big_acc[i], in1.big_acc[i]), "B1 big_acc");
    }
    Check(Near(out1.big_yaw, in1.big_yaw) && Near(out1.big_yaw_vel, in1.big_yaw_vel), "B1 encoder");

    HostVisionBUplinkFrame mirror1{};
    std::memcpy(&mirror1, raw1, sizeof(mirror1));
    Check(mirror1.header[0] == 'R' && mirror1.header[1] == 'M' && mirror1.type == 2U, "B1 mirror head");
    Check(Near(mirror1.big_acc[2], 9.80665f) && Near(mirror1.big_yaw_rad, -2.125f), "B1 mirror fields");

    // Golden Vector B2: 正负混合非零，全组有效，不同符号组合
    VisionBPayload in2{};
    in2.mcu_tx_ms = 0x00001024U;
    in2.status = kVisionBStatusBigImu | kVisionBStatusBigEncoder;
    in2.big_q[0] = -0.5f;
    in2.big_q[1] = 0.5f;
    in2.big_q[2] = 0.5f;
    in2.big_q[3] = -0.5f;
    in2.big_gyro[0] = 0.75f;
    in2.big_gyro[1] = -0.5f;
    in2.big_gyro[2] = 2.25f;
    in2.big_acc[0] = -1.25f;
    in2.big_acc[1] = 2.5f;
    in2.big_acc[2] = -9.75f;
    in2.big_yaw = 1.625f;
    in2.big_yaw_vel = -2.5f;

    uint8_t raw2[kVisionBFrameSize]{};
    EncodeVisionBFrame(in2, raw2);
    PrintHex("GOLDEN_B2", raw2, sizeof(raw2));

    VisionBPayload out2{};
    Check(DecodeVisionBFrame(raw2, out2), "B2 decode ok");
    Check(out2.mcu_tx_ms == in2.mcu_tx_ms && Near(out2.big_yaw_vel, in2.big_yaw_vel), "B2 fields");

    // 错误类型拒绝
    raw2[2] = 0x01U;
    Check(!DecodeVisionBFrame(raw2, out2), "B2 wrong type rejected");
}

void TestVisionDownlink()
{
    using namespace Communication;

    // Golden Vector DL1: 29B RM 下行控制包（mode=2 控制云台且开火，正负混合）
    VisionDownlinkCommand in{};
    in.raw_mode = 2U;
    in.yaw = -0.875f;
    in.yaw_vel = 1.25f;
    in.yaw_acc = -4.5f;
    in.pitch = 0.25f;
    in.pitch_vel = -0.5f;
    in.pitch_acc = 2.0f;

    uint8_t raw[kVisionDownlinkFrameSize]{};
    EncodeVisionDownlinkFrame(in, raw);
    PrintHex("GOLDEN_DL1", raw, sizeof(raw));

    VisionDownlinkCommand out{};
    Check(DecodeVisionDownlinkFrame(raw, out), "DL1 decode ok");
    Check(out.raw_mode == 2U && out.effective_mode == 2U, "DL1 mode");
    Check(Near(out.yaw, in.yaw) && Near(out.yaw_vel, in.yaw_vel) && Near(out.yaw_acc, in.yaw_acc), "DL1 yaw");
    Check(Near(out.pitch, in.pitch) && Near(out.pitch_vel, in.pitch_vel) && Near(out.pitch_acc, in.pitch_acc),
          "DL1 pitch");

    // 非法 mode (>2) 应降级为 effective_mode=0
    VisionDownlinkCommand bad_mode = in;
    bad_mode.raw_mode = 5U;
    uint8_t raw_bad_mode[kVisionDownlinkFrameSize]{};
    EncodeVisionDownlinkFrame(bad_mode, raw_bad_mode);
    Check(DecodeVisionDownlinkFrame(raw_bad_mode, out) && out.effective_mode == 0U, "DL mode>2 fallback to 0");

    // NaN 载荷拒绝
    VisionDownlinkCommand nan_cmd = in;
    nan_cmd.pitch = std::numeric_limits<float>::quiet_NaN();
    uint8_t raw_nan[kVisionDownlinkFrameSize]{};
    EncodeVisionDownlinkFrame(nan_cmd, raw_nan);
    Check(!DecodeVisionDownlinkFrame(raw_nan, out), "DL NaN rejected");

    // 旧 SP 帧头拒绝（即使重算 CRC）
    uint8_t legacy_sp[kVisionDownlinkFrameSize]{};
    std::memcpy(legacy_sp, raw, sizeof(legacy_sp));
    legacy_sp[0] = 0x53U;
    legacy_sp[1] = 0x50U;
    WriteU16(legacy_sp + 27, Crc16Reflected(legacy_sp, 27, kVisionCrcPoly));
    Check(!DecodeVisionDownlinkFrame(legacy_sp, out), "Legacy SP header rejected");

    // 四元数有效性检查
    const float zero_q[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    const float valid_q[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    const float nan_q[4] = {1.0f, std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f};
    Check(!IsValidQuaternion(zero_q), "Zero quaternion rejected");
    Check(IsValidQuaternion(valid_q), "Unit quaternion accepted");
    Check(!IsValidQuaternion(nan_q), "NaN quaternion rejected");
}
} // namespace

int main()
{
    TestVisionA();
    TestVisionB();
    TestVisionDownlink();
    if (failures != 0)
    {
        std::fprintf(stderr, "Total failures: %d\n", failures);
        return 1;
    }
    std::printf("vision_protocol_test PASS\n");
    return 0;
}
