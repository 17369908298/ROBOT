#pragma once

/**
 * @file power_id_frame.hpp
 * @brief 电机功率辨识采集帧定义、CRC16-CCITT 校验及编解码工具（零 HAL/RTOS 依赖）。
 *
 * 线格式约定：
 * - 小端字节序（STM32F407 与 x86/x64 主机一致），紧凑打包无隐式填充。
 * - 所有物理量均标注单位：电流 A，角速度 rad/s，电压 V，功率 W，能量 J，温度 ℃。
 * - 帧长度：4 电机时为 92 字节（4B 帧头 + 86B 载荷 + 2B CRC16，通用公式 44 + 12*N）。
 */

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace Sentry::PowerId
{

inline constexpr uint8_t kSyncByte0 = 0x5AU;
inline constexpr uint8_t kSyncByte1 = 0xA5U;
inline constexpr uint8_t kProtocolVersion = 1U;
inline constexpr uint8_t kMaxMotors = 8U;

/** @brief 采集运行模式。 */
enum class CaptureMode : uint8_t
{
    Idle = 0U,             /**< 空闲，不输出激励也不录制。 */
    ManualGuided = 1U,     /**< 下地整车模式：遥控器完全控制速度，仅记录情景标签与数据。 */
    AutoCurrentSweep = 2U, /**< 架空台架模式：由 ScenarioPlayer 输出受限电流扫频激励。 */
    AutoSpeedSweep = 3U,   /**< 架空四轮模式：由 ScenarioPlayer 输出目标转速，复用轮速 PID 闭环。 */
};

/** @brief 实测功率真值来源。 */
enum class PowerSource : uint8_t
{
    None = 0U,               /**< 无有效功率真值。 */
    ExternalUartMeter = 1U,  /**< 外接串口功率计。 */
    SupercapTelemetry = 2U,  /**< 超级电容遥测。 */
    RefereeBufferDelta = 3U, /**< 裁判 0x0202 缓冲能量反推（仅辅助校验）。 */
};

/** @brief 采集帧状态位域（flags）。 */
namespace FrameFlags
{
inline constexpr uint8_t kRecording = 1U << 0;
inline constexpr uint8_t kPowerLimitEnabled = 1U << 1;
inline constexpr uint8_t kPowerLimited = 1U << 2;
inline constexpr uint8_t kPowerFault = 1U << 3;
inline constexpr uint8_t kSafetyAbort = 1U << 4;
inline constexpr uint8_t kChassisEnabled = 1U << 5;
inline constexpr uint8_t kMotorOffline = 1U << 6;
inline constexpr uint8_t kRemoteOverride = 1U << 7;
} // namespace FrameFlags

/**
 * @brief 标准采集帧（模板参数 N 为电机数量，支持 1..8）。
 * @tparam N 电机数量（CHASSIS 全向轮为 4）。
 */
template <uint8_t N> struct Frame
{
    static_assert(N >= 1U && N <= kMaxMotors, "PowerId Frame supports 1..8 motors");

    static constexpr uint8_t kMotorCount = N;
    static constexpr size_t kEncodedSize = 44U + static_cast<size_t>(N) * 12U;

    uint32_t seq{0U};           /**< 连续帧序号，用于主机端精确统计丢帧。 */
    uint32_t tick_us{0U};       /**< 控制周期微秒时间戳。 */
    uint32_t meter_tick_us{0U}; /**< 功率计最近一次采样到达时的微秒时间戳。 */

    uint8_t mode{static_cast<uint8_t>(CaptureMode::Idle)};
    uint8_t scenario_id{0U};
    uint8_t phase_id{0U};
    uint8_t repeat_idx{0U};

    uint8_t flags{0U};
    uint8_t power_source{static_cast<uint8_t>(PowerSource::None)};
    uint8_t power_valid{0U};
    uint8_t temp_max_c{0U};

    uint16_t dropped_total{0U}; /**< 累计因缓冲满丢弃的帧数（饱和到 65535）。 */
    uint16_t buf_energy_j{0U};  /**< 裁判 0x0202 缓冲能量 [J]。 */
    uint16_t ref_limit_w{0U};   /**< 裁判 0x0201 底盘功率上限 [W]。 */

    float v_bus_v{0.0f};            /**< 母线电压 [V]。 */
    float i_bus_a{0.0f};            /**< 母线电流 [A]。 */
    float p_meas_w{0.0f};           /**< 实测总功率 [W]。 */
    float i_cmd_a[N]{};             /**< 控制指令电流 [A]（电机原始正方向）。 */
    float i_fb_a[N]{};              /**< 电机反馈电流 [A]（电机原始正方向）。 */
    float w_rotor_radps[N]{};       /**< 转子角速度 [rad/s]（电机原始正方向）。 */
};

/** @brief 计算 CRC16-CCITT（多项式 0x1021，初值 0xFFFF）。 */
inline uint16_t crc16_ccitt(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0U; i < len; ++i)
    {
        crc ^= static_cast<uint16_t>(data[i]) << 8U;
        for (uint8_t bit = 0U; bit < 8U; ++bit)
        {
            if ((crc & 0x8000U) != 0U)
                crc = static_cast<uint16_t>((crc << 1U) ^ 0x1021U);
            else
                crc = static_cast<uint16_t>(crc << 1U);
        }
    }
    return crc;
}

namespace detail
{
inline void write_u16_le(uint8_t *out, uint16_t v)
{
    out[0] = static_cast<uint8_t>(v & 0xFFU);
    out[1] = static_cast<uint8_t>((v >> 8U) & 0xFFU);
}

inline void write_u32_le(uint8_t *out, uint32_t v)
{
    out[0] = static_cast<uint8_t>(v & 0xFFU);
    out[1] = static_cast<uint8_t>((v >> 8U) & 0xFFU);
    out[2] = static_cast<uint8_t>((v >> 16U) & 0xFFU);
    out[3] = static_cast<uint8_t>((v >> 24U) & 0xFFU);
}

inline void write_f32_le(uint8_t *out, float v)
{
    uint32_t bits = 0U;
    std::memcpy(&bits, &v, sizeof(bits));
    write_u32_le(out, bits);
}

inline uint16_t read_u16_le(const uint8_t *in)
{
    return static_cast<uint16_t>(in[0]) | (static_cast<uint16_t>(in[1]) << 8U);
}

inline uint32_t read_u32_le(const uint8_t *in)
{
    return static_cast<uint32_t>(in[0]) | (static_cast<uint32_t>(in[1]) << 8U) |
           (static_cast<uint32_t>(in[2]) << 16U) | (static_cast<uint32_t>(in[3]) << 24U);
}

inline float read_f32_le(const uint8_t *in)
{
    const uint32_t bits = read_u32_le(in);
    float v = 0.0f;
    std::memcpy(&v, &bits, sizeof(v));
    return v;
}
} // namespace detail

/**
 * @brief 将采集帧编码为固定小端二进制字节流（无动态分配，O(N)）。
 * @return 实际写入字节数（成功为 Frame<N>::kEncodedSize，缓冲不足返回 0）。
 */
template <uint8_t N>
inline size_t encode_frame(const Frame<N> &f, uint8_t *out, size_t capacity)
{
    if (out == nullptr || capacity < Frame<N>::kEncodedSize)
        return 0U;

    size_t pos = 0U;
    out[pos++] = kSyncByte0;
    out[pos++] = kSyncByte1;
    out[pos++] = kProtocolVersion;
    out[pos++] = N;

    detail::write_u32_le(out + pos, f.seq);
    pos += 4U;
    detail::write_u32_le(out + pos, f.tick_us);
    pos += 4U;
    detail::write_u32_le(out + pos, f.meter_tick_us);
    pos += 4U;

    out[pos++] = f.mode;
    out[pos++] = f.scenario_id;
    out[pos++] = f.phase_id;
    out[pos++] = f.repeat_idx;

    out[pos++] = f.flags;
    out[pos++] = f.power_source;
    out[pos++] = f.power_valid;
    out[pos++] = f.temp_max_c;

    detail::write_u16_le(out + pos, f.dropped_total);
    pos += 2U;
    detail::write_u16_le(out + pos, f.buf_energy_j);
    pos += 2U;
    detail::write_u16_le(out + pos, f.ref_limit_w);
    pos += 2U;

    detail::write_f32_le(out + pos, f.v_bus_v);
    pos += 4U;
    detail::write_f32_le(out + pos, f.i_bus_a);
    pos += 4U;
    detail::write_f32_le(out + pos, f.p_meas_w);
    pos += 4U;

    for (uint8_t i = 0U; i < N; ++i)
    {
        detail::write_f32_le(out + pos, f.i_cmd_a[i]);
        pos += 4U;
    }
    for (uint8_t i = 0U; i < N; ++i)
    {
        detail::write_f32_le(out + pos, f.i_fb_a[i]);
        pos += 4U;
    }
    for (uint8_t i = 0U; i < N; ++i)
    {
        detail::write_f32_le(out + pos, f.w_rotor_radps[i]);
        pos += 4U;
    }

    const uint16_t crc = crc16_ccitt(out, pos);
    detail::write_u16_le(out + pos, crc);
    pos += 2U;
    // 校验布局偏移：固定头 4 + 时间戳 12 + 元数据 8 + u16*3 6 + f32*3 12 + motor*12 + crc 2 = 44 + 12N
    return pos;
}

} // namespace Sentry::PowerId
