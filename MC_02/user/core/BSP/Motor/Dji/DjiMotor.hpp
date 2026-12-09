#ifndef DJI_MOTOR_HPP
#define DJI_MOTOR_HPP

#pragma once
// 基础DJI电机实现
#include "../MotorBase.hpp"

namespace BSP::Motor::Dji
{
inline constexpr double PI = 3.14159265358979323846;
// 参数结构体定义
struct Parameters
{
    double reduction_ratio;      // 减速比
    double torque_constant;      // 力矩常数 (Nm/A)
    double feedback_current_max; // 反馈最大电流 (A)
    double current_max;          // 最大电流 (A)
    double encoder_resolution;   // 编码器分辨率

    // 自动计算的参数
    double encoder_to_deg; // 编码器值转角度系数
    double encoder_to_rpm;
    double rpm_to_radps;                    // RPM转角速度系数
    double current_to_torque_coefficient;   // 电流转扭矩系数
    double feedback_to_current_coefficient; // 反馈电流转电流系数
    double deg_to_real;                     // 角度转实际角度系数

    static constexpr double deg_to_rad = 0.017453292519611;
    static constexpr double rad_to_deg = 1 / 0.017453292519611;

    // 构造函数带参数计算
    Parameters(double rr, double tc, double fmc, double mc, double er)
        : reduction_ratio(rr), torque_constant(tc), feedback_current_max(fmc), current_max(mc), encoder_resolution(er)
    {

        encoder_to_deg = 360.0 / encoder_resolution;
        rpm_to_radps = 1 / reduction_ratio / 60 * 2 * PI;
        encoder_to_rpm = 1 / reduction_ratio;
        current_to_torque_coefficient =  torque_constant / feedback_current_max * current_max;
        feedback_to_current_coefficient = current_max / feedback_current_max;
        deg_to_real = 1 / reduction_ratio;
    }
};

/**
 * @brief 大疆电机的基类
 *
 * @tparam N 电机总数
 */
template <uint8_t N> class DjiMotorBase : public MotorBase<N>
{
  protected:
    /**
     * @brief Construct a new Dji Motor Base object
     *
     * @param can_id can的初始id 比如3508与20066就是0x200
     * @param params 初始化转换国际单位的参数
     */
    DjiMotorBase(uint16_t Init_id, const uint8_t (&recv_idxs)[N], uint32_t send_idxs, Parameters params,
                 ClassicCan::ICanPort *port)
        : init_address(Init_id), port_(port), params_(params)
    {
        // 初始化 recv_idxs_ 和 send_idxs_
        for (uint8_t i = 0; i < N; ++i)
        {
            recv_idxs_[i] = recv_idxs[i];
        }
        send_idxs_ = send_idxs;
    }

  public:
    void Parse(const ClassicCan::ICanPort &source, const ClassicCan::Frame &frame,
               uint32_t received_ms) override
    {
        if (&source != port_ || frame.dlc != 8U || frame.is_extended_id || frame.is_remote_frame ||
            !ClassicCan::valid(frame))
            return;

        for (uint8_t i = 0; i < N; ++i)
        {
            if (frame.id == static_cast<uint32_t>(init_address) + recv_idxs_[i])
            {
                feedback_[i].angle = decode_signed_be(frame.data);
                feedback_[i].velocity = decode_signed_be(frame.data + 2);
                feedback_[i].current = decode_signed_be(frame.data + 4);
                feedback_[i].temperature = frame.data[6];
                feedback_[i].unused = frame.data[7];
                Configure(i);
                this->updateTimestamp(i + 1, received_ms);
            }
        }
    }

    // id 是组帧的 1–4 通道号。
    void setCAN(int16_t data, int id)
    {
        if (id < 1 || id > 4) return;
        const uint16_t bits = static_cast<uint16_t>(data);
        msd.data[(id - 1) * 2] = static_cast<uint8_t>(bits >> 8);
        msd.data[(id - 1) * 2 + 1] = static_cast<uint8_t>(bits);
    }

    ClassicCan::TxResult sendCAN()
    {
        if (send_idxs_ > 0x7FFU)
            return ClassicCan::TxResult::InvalidFrame;
        if (port_ == nullptr)
            return ClassicCan::TxResult::NotStarted;
        ClassicCan::Frame frame = msd;
        frame.id = send_idxs_;
        frame.dlc = sizeof(frame.data);
        return port_->send_classic(frame);
    }

  protected:
    struct alignas(uint64_t) DjiMotorfeedback
    {
        int16_t angle;
        int16_t velocity;
        int16_t current;
        uint8_t temperature;
        uint8_t unused;
    };

    /**
     * @brief Create a Params object
     *
     * @param rr 减速比
     * @param tc 力矩常数
     * @param fmc 反馈电流最大值
     * @param mc 真实电流最大值
     * @param er 编码器分辨率
     * @return Parameters
     */
    Parameters CreateParams(double rr, double tc, double fmc, double mc, double er) const
    {
        return Parameters(rr, tc, fmc, mc, er);
    }

    // // 定义参数生成方法的虚函数
    // virtual Parameters GetParameters() = 0; // 纯虚函数要求子类必须实现

  private:
    static int16_t decode_signed_be(const uint8_t *data)
    {
        const uint16_t bits = (static_cast<uint16_t>(data[0]) << 8) | data[1];
        const int32_t value = bits < 0x8000U ? bits : static_cast<int32_t>(bits) - 0x10000;
        return static_cast<int16_t>(value);
    }

    /**
     * @brief 将反馈数据转换为国际单位
     *
     * @param i 存结构体的id号
     */
    void Configure(size_t i)
    {
        const auto &params = params_;

        this->unit_data_[i].angle_Deg = feedback_[i].angle * params.encoder_to_deg;

        this->unit_data_[i].angle_Rad = this->unit_data_[i].angle_Deg * params.deg_to_rad;

        this->unit_data_[i].velocity_Rad = feedback_[i].velocity * params.rpm_to_radps;

        this->unit_data_[i].velocity_Rpm = feedback_[i].velocity * params.encoder_to_rpm;

        this->unit_data_[i].current_A = feedback_[i].current * params.feedback_to_current_coefficient;

        this->unit_data_[i].torque_Nm = feedback_[i].current * params.current_to_torque_coefficient;

        this->unit_data_[i].temperature_C = feedback_[i].temperature;

        if (!this->feedback_received_[i]) {this->unit_data_[i].last_angle=this->unit_data_[i].angle_Deg; this->unit_data_[i].add_angle=0.0;}
        double lastData = this->unit_data_[i].last_angle;
        double Data = this->unit_data_[i].angle_Deg;

        if (Data - lastData < -180) // 正转
            this->unit_data_[i].add_angle += (360 - lastData + Data) * params.deg_to_real;
        else if (Data - lastData > 180) // 反转
            this->unit_data_[i].add_angle += -(360 - Data + lastData) * params.deg_to_real;
        else
            this->unit_data_[i].add_angle += (Data - lastData) * params.deg_to_real;

        this->unit_data_[i].last_angle = Data;
        // 角度计算逻辑...
    }

    const uint16_t init_address;    // 初始地址
    DjiMotorfeedback feedback_[N]; // 反馈数据
    uint8_t recv_idxs_[N];         // ID索引
    uint32_t send_idxs_;
    ClassicCan::ICanPort *const port_;
    ClassicCan::Frame msd{};



  public:
    Parameters params_; // 转国际单位参数列表

};

/**
 * @brief 配置2006电机的参数
 *
 * @tparam N 电机数量
 */
template <uint8_t N> class GM2006 : public DjiMotorBase<N>
{
  public:
    GM2006(uint16_t Init_id, const uint8_t (&recv_idxs)[N], uint32_t send_idxs,
           ClassicCan::ICanPort *port, double reduction_ratio=36.0)
        : DjiMotorBase<N>(Init_id, recv_idxs, send_idxs,
                          // 直接构造参数对象
                          Parameters(reduction_ratio, 0.18 / 36.0, 16384, 10, 8192), port)
    {
    }
};

/**
 * @brief 配置3508电机的参数
 *
 * @tparam N 电机数量
 */
template <uint8_t N> class GM3508 : public DjiMotorBase<N>
{
  private:
    // 定义参数生成方法
    // Parameters GetParameters() override
    // {
    //     return DjiMotorBase<N>::CreateParams(1, 0.3 * 1.0 / 19.0, 16384, 20, 8192);
    // }

  public:
    // 子类构造时传递参数
    /**
     * @brief dji电机构造函数
     *
     * @param Init_id 初始ID
     * @param recv_idxs_ 电机ID列表
     * @param reduction_ratio 累计角度和速度的减速比，1 为转子端
     */
    GM3508(uint16_t Init_id, const uint8_t (&recv_idxs)[N], uint32_t send_idxs,
           ClassicCan::ICanPort *port,
           double reduction_ratio = 1.0)
        : DjiMotorBase<N>(Init_id, recv_idxs, send_idxs,
                          // 直接构造参数对象
                          Parameters(reduction_ratio, 0.3 / 1.0, 16384, 20, 8192), port)
    {
    }
};

/**
 * @brief 配置6020电机的参数
 *
 * @tparam N 电机数量
 */
template <uint8_t N> class GM6020 : public DjiMotorBase<N>
{
  private:
    // // 定义参数生成方法
    // Parameters GetParameters() override
    // {
    //     return DjiMotorBase<N>::CreateParams(1.0, 0.7 * 1.0, 16384, 3, 8192);
    // }

  public:
    // 子类构造时传递参数
    /**
     * @brief dji电机构造函数
     *
     * @param Init_id 初始ID
     * @param recv_idxs_ 电机ID列表
     */
    GM6020(uint16_t Init_id, const uint8_t (&recv_idxs)[N], uint32_t send_idxs,
           ClassicCan::ICanPort *port)
        : DjiMotorBase<N>(Init_id, recv_idxs, send_idxs,
                          // 直接构造参数对象
                          Parameters(1.0, 0.7 * 1.0, 16384, 3, 8192), port)
    {
    }
};

/**
 * @brief 电机实例
 * 模板内的参数为电机的总数量，这里为假设有两个电机
 * 构造函数的第一个参数为初始ID，第二个参数为电机ID列表,第三个参数是发送的ID
 *
 */

// inline GM3508<4> Motor3508(0x200, {1, 2, 3, 4}, 0x200);


} // namespace BSP::Motor::Dji

#endif
