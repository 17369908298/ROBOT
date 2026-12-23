#pragma once

/**
 * @file power_id_meter.hpp
 * @brief 外接串口功率计字节流解码抽象（零 HAL/RTOS 依赖）。
 *
 * 提供两种通用参考实现，实际接入具体型号功率计时仅需实现或替换解析器：
 * 1. AsciiPowerMeterParser：解析行文本 "V,I,P\n" 或 "V,I\n" 或 "P\n"（便于调试/常见串口表）。
 * 2. BinaryPowerMeterParser：解析 18B 紧凑二进制帧 [0xAA, 0x55, tick_ms(u32), v(f32), i(f32), p(f32), crc16]。
 */

#include "power_id_frame.hpp"
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace Sentry::PowerId
{

/** @brief 统一功率计采样结果。 */
struct MeterSample
{
    uint32_t timestamp_us{0U}; /**< MCU 收到完整帧时的微秒时间戳。 */
    float v_bus_v{0.0f};       /**< 母线电压 [V]。 */
    float i_bus_a{0.0f};       /**< 母线电流 [A]。 */
    float p_meas_w{0.0f};      /**< 实测功率 [W]。 */
    bool valid{false};         /**< 是否成功收到至少一帧合法且有限的数据。 */
    uint32_t seq{0U};          /**< 合法帧递增计数，用于新鲜度检测。 */

    bool is_fresh(uint32_t now_us, uint32_t timeout_us) const noexcept
    {
        return valid && (now_us - timestamp_us) < timeout_us;
    }
};

/**
 * @brief 通用 ASCII 串口功率计解析器。
 *
 * 支持格式（空白字符与正负号均支持）：
 * - "P\n"      -> 仅更新 p_meas_w
 * - "V,I\n"    -> 更新 v_bus_v、i_bus_a，并计算 p_meas_w = V * I
 * - "V,I,P\n"  -> 直接更新 v_bus_v、i_bus_a、p_meas_w
 */
class AsciiPowerMeterParser
{
  public:
    static constexpr size_t kLineCapacity = 64U;

    void reset() noexcept
    {
        line_len_ = 0U;
        overflow_ = false;
        latest_ = {};
        error_count_ = 0U;
    }

    /** @brief 逐字节喂入串口接收数据，解析出新样本时返回 true。 */
    bool feed_byte(uint8_t byte, uint32_t now_us) noexcept
    {
        if (byte == '\n' || byte == '\r')
        {
            if (line_len_ == 0U && !overflow_)
                return false;
            const bool ok = !overflow_ && parse_line(now_us);
            line_len_ = 0U;
            overflow_ = false;
            if (!ok)
                ++error_count_;
            return ok;
        }
        if (overflow_)
            return false;
        if (line_len_ >= kLineCapacity - 1U)
        {
            overflow_ = true;
            return false;
        }
        line_[line_len_++] = static_cast<char>(byte);
        return false;
    }

    uint32_t feed(const uint8_t *data, size_t len, uint32_t now_us) noexcept
    {
        uint32_t updated = 0U;
        if (data == nullptr)
            return 0U;
        for (size_t i = 0U; i < len; ++i)
        {
            if (feed_byte(data[i], now_us))
                ++updated;
        }
        return updated;
    }

    const MeterSample &latest() const noexcept { return latest_; }
    uint32_t error_count() const noexcept { return error_count_; }

  private:
    static bool parse_float_field(const char *s, size_t len, float &out) noexcept
    {
        size_t i = 0U;
        while (i < len && (s[i] == ' ' || s[i] == '\t'))
            ++i;
        size_t end = len;
        while (end > i && (s[end - 1U] == ' ' || s[end - 1U] == '\t'))
            --end;
        if (i >= end)
            return false;

        bool neg = false;
        if (s[i] == '+' || s[i] == '-')
        {
            neg = (s[i] == '-');
            ++i;
        }
        if (i >= end)
            return false;

        double val = 0.0;
        bool has_digit = false;
        while (i < end && s[i] >= '0' && s[i] <= '9')
        {
            val = val * 10.0 + static_cast<double>(s[i] - '0');
            has_digit = true;
            ++i;
        }
        if (i < end && s[i] == '.')
        {
            ++i;
            double place = 0.1;
            while (i < end && s[i] >= '0' && s[i] <= '9')
            {
                val += static_cast<double>(s[i] - '0') * place;
                place *= 0.1;
                has_digit = true;
                ++i;
            }
        }
        if (!has_digit || i != end)
            return false;

        const float signed_val = static_cast<float>(neg ? -val : val);
        if (!std::isfinite(signed_val))
            return false;
        out = signed_val;
        return true;
    }

    bool parse_line(uint32_t now_us) noexcept
    {
        float values[3]{};
        size_t count = 0U;
        size_t start = 0U;
        for (size_t i = 0U; i <= line_len_; ++i)
        {
            if (i == line_len_ || line_[i] == ',' || line_[i] == ';')
            {
                if (count >= 3U)
                    return false;
                if (!parse_float_field(line_ + start, i - start, values[count]))
                    return false;
                ++count;
                start = i + 1U;
            }
        }
        if (count == 1U)
        {
            latest_.v_bus_v = 0.0f;
            latest_.i_bus_a = 0.0f;
            latest_.p_meas_w = values[0];
        }
        else if (count == 2U)
        {
            latest_.v_bus_v = values[0];
            latest_.i_bus_a = values[1];
            latest_.p_meas_w = values[0] * values[1];
        }
        else if (count == 3U)
        {
            latest_.v_bus_v = values[0];
            latest_.i_bus_a = values[1];
            latest_.p_meas_w = values[2];
        }
        else
        {
            return false;
        }
        if (!std::isfinite(latest_.p_meas_w))
            return false;
        latest_.timestamp_us = now_us;
        latest_.valid = true;
        ++latest_.seq;
        return true;
    }

    char line_[kLineCapacity]{};
    size_t line_len_{0U};
    bool overflow_{false};
    MeterSample latest_{};
    uint32_t error_count_{0U};
};

/**
 * @brief 通用二进制串口功率计解析器（高频低开销，自带 CRC16-CCITT）。
 *
 * 帧布局（共 20 字节，小端）：
 * [0]=0xAA, [1]=0x55, [2..5]=meter_seq_or_tick_ms(u32), [6..9]=v_bus(f32),
 * [10..13]=i_bus(f32), [14..17]=p_meas(f32), [18..19]=crc16(0..17)
 */
class BinaryPowerMeterParser
{
  public:
    static constexpr uint8_t kHead0 = 0xAAU;
    static constexpr uint8_t kHead1 = 0x55U;
    static constexpr size_t kFrameSize = 20U;

    void reset() noexcept
    {
        pos_ = 0U;
        latest_ = {};
        error_count_ = 0U;
    }

    bool feed_byte(uint8_t byte, uint32_t now_us) noexcept
    {
        if (pos_ == 0U)
        {
            if (byte == kHead0)
                buf_[pos_++] = byte;
            return false;
        }
        if (pos_ == 1U)
        {
            if (byte == kHead1)
            {
                buf_[pos_++] = byte;
            }
            else if (byte != kHead0)
            {
                pos_ = 0U;
            }
            return false;
        }
        buf_[pos_++] = byte;
        if (pos_ < kFrameSize)
            return false;

        pos_ = 0U;
        const uint16_t expected_crc = detail::read_u16_le(buf_ + 18U);
        const uint16_t actual_crc = crc16_ccitt(buf_, 18U);
        if (expected_crc != actual_crc)
        {
            ++error_count_;
            return false;
        }
        const float v = detail::read_f32_le(buf_ + 6U);
        const float i = detail::read_f32_le(buf_ + 10U);
        const float p = detail::read_f32_le(buf_ + 14U);
        if (!std::isfinite(v) || !std::isfinite(i) || !std::isfinite(p))
        {
            ++error_count_;
            return false;
        }
        latest_.v_bus_v = v;
        latest_.i_bus_a = i;
        latest_.p_meas_w = p;
        latest_.timestamp_us = now_us;
        latest_.valid = true;
        ++latest_.seq;
        return true;
    }

    uint32_t feed(const uint8_t *data, size_t len, uint32_t now_us) noexcept
    {
        uint32_t updated = 0U;
        if (data == nullptr)
            return 0U;
        for (size_t i = 0U; i < len; ++i)
        {
            if (feed_byte(data[i], now_us))
                ++updated;
        }
        return updated;
    }

    const MeterSample &latest() const noexcept { return latest_; }
    uint32_t error_count() const noexcept { return error_count_; }

  private:
    uint8_t buf_[kFrameSize]{};
    size_t pos_{0U};
    MeterSample latest_{};
    uint32_t error_count_{0U};
};

/**
 * @brief 12 字节裸三 float 串口功率计解析器（历史协议，无帧头无 CRC）。
 *
 * 帧布局（小端，依赖 UART IDLE 空闲中断按整包分帧）：
 * [0..3]=voltage(float, V), [4..7]=current(float, A), [8..11]=power(float, W)
 */
class RawFloat3PowerMeterParser
{
  public:
    static constexpr size_t kPacketSize = 12U;

    struct Bounds
    {
        float max_abs_voltage_v{60.0f};
        float max_abs_current_a{200.0f};
        float max_abs_power_w{2500.0f};
    };

    void set_bounds(const Bounds &bounds) noexcept { bounds_ = bounds; }

    void reset() noexcept
    {
        latest_ = {};
        error_count_ = 0U;
    }

    /**
     * @brief 解析一包 UART IDLE 中断收到的原始字节。
     * @param data 数据首地址。
     * @param size 本次空闲中断收到的字节数（必须严格等于 12）。
     * @param now_us 接收时刻的微秒时间戳。
     * @return 校验通过并更新 latest() 返回 true；否则累加 error_count() 并返回 false。
     */
    bool parse_packet(const uint8_t *data, size_t size, uint32_t now_us) noexcept
    {
        if (data == nullptr || size != kPacketSize)
        {
            ++error_count_;
            return false;
        }
        const float v = detail::read_f32_le(data);
        const float i = detail::read_f32_le(data + 4U);
        const float p = detail::read_f32_le(data + 8U);
        if (!std::isfinite(v) || !std::isfinite(i) || !std::isfinite(p) ||
            std::fabs(v) > bounds_.max_abs_voltage_v ||
            std::fabs(i) > bounds_.max_abs_current_a ||
            std::fabs(p) > bounds_.max_abs_power_w)
        {
            ++error_count_;
            return false;
        }
        latest_.v_bus_v = v;
        latest_.i_bus_a = i;
        latest_.p_meas_w = p;
        latest_.timestamp_us = now_us;
        latest_.valid = true;
        ++latest_.seq;
        return true;
    }

    const MeterSample &latest() const noexcept { return latest_; }
    uint32_t error_count() const noexcept { return error_count_; }

  private:
    Bounds bounds_{};
    MeterSample latest_{};
    uint32_t error_count_{0U};
};

} // namespace Sentry::PowerId
