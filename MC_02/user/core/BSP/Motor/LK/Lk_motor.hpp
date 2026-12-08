#ifndef LK_MOTOR_HPP
#define LK_MOTOR_HPP

#pragma once

#include "../MotorBase.hpp"
#include <cstring>

namespace BSP::Motor::LK
{
   struct Route
   {
       ClassicCan::ICanPort *port;
       uint32_t receive_id;
       uint32_t transmit_id;

       bool valid_ids() const { return receive_id <= 0x7FFU && transmit_id <= 0x7FFU; }
   };

   // 参数结构体定义
   struct Parameters
   {
       float reduction_ratio;      // 减速比
       float torque_constant;      // 力矩常数 (Nm/A)
       float feedback_current_max; // 反馈最大电流 (A)
       float current_max;          // 最大电流 (A)
       float encoder_resolution;   // 编码器分辨率

       // 自动计算的参数
       float encoder_to_deg; // 编码器值转角度系数
       float speed_dps_to_rpm;                // 协议速度为转子轴 deg/s，换算到输出轴 rpm
       float speed_dps_to_radps;              // 协议速度换算到输出轴 rad/s
       float current_to_torque_coefficient;   // 电流转扭矩系数   
       float feedback_to_current_coefficient; // 反馈电流转电流系数
       float deg_to_real;                     // 角度转实际角度系数

       static constexpr float deg_to_rad = 0.017453292519611f;
       static constexpr float rad_to_deg = 1.0f / deg_to_rad;

       // 构造函数带参数计算
       Parameters(float rr, float tc, float fmc, float mc, float er)
           : reduction_ratio(rr), torque_constant(tc), feedback_current_max(fmc), 
             current_max(mc), encoder_resolution(er)
       {
           encoder_to_deg = 360.0f / encoder_resolution;
           speed_dps_to_rpm = 1.0f / (6.0f * reduction_ratio);
           speed_dps_to_radps = deg_to_rad / reduction_ratio;
           current_to_torque_coefficient = reduction_ratio * torque_constant / feedback_current_max * current_max;
           feedback_to_current_coefficient = current_max / feedback_current_max;
           deg_to_real = 1.0f / reduction_ratio;
       }
   };

   /**
    * @brief LK电机基类
    */
   template <uint8_t N> 
   class LkMotorBase : public MotorBase<N, float>
   {
   protected:
       struct alignas(uint64_t) LkMotorFeedback
       {
           uint8_t cmd;
           uint8_t temperature;
           int16_t current;
           int16_t velocity;
           uint16_t angle;
       };

       struct MultiAngleData
       {
           float total_angle;
           float last_angle;
           bool allow_accumulate;
           bool is_initialized;
       };

       /**
        * @brief 构造函数
        */
        LkMotorBase(const Route (&routes)[N], Parameters params)
            : params_(params)
        {
            for (uint8_t i = 0; i < N; ++i)
            {
                routes_[i] = routes[i];
                // 初始化多圈角度数据
                multi_angle_data_[i].total_angle = 0.0f;
                multi_angle_data_[i].last_angle = 0.0f;
                multi_angle_data_[i].allow_accumulate = false;
                multi_angle_data_[i].is_initialized = false;
            }
        }

    private:
        void Configure(size_t i)
        {
            const auto &params = params_;

            const float angle_deg = feedback_[i].angle * params.encoder_to_deg;
            this->unit_data_[i].angle_Deg = angle_deg;
            this->unit_data_[i].angle_Rad = angle_deg * params.deg_to_rad;
            this->unit_data_[i].velocity_Rad = feedback_[i].velocity * params.speed_dps_to_radps;
            this->unit_data_[i].velocity_Rpm = feedback_[i].velocity * params.speed_dps_to_rpm;
            this->unit_data_[i].current_A = feedback_[i].current * params.feedback_to_current_coefficient;
            this->unit_data_[i].torque_Nm = feedback_[i].current * params.current_to_torque_coefficient;
            this->unit_data_[i].temperature_C = feedback_[i].temperature;

            // 多圈角度计算
            if (multi_angle_data_[i].allow_accumulate) 
            {
                if (!multi_angle_data_[i].is_initialized)
                {
                    multi_angle_data_[i].last_angle = angle_deg;
                    multi_angle_data_[i].is_initialized = true;
                }
                else
                {
                    const float last_angle = multi_angle_data_[i].last_angle;
                    float delta = angle_deg - last_angle;
                    
                    // 处理360°跳变
                    if (delta > 180.0f) 
                        delta -= 360.0f;
                    else if (delta < -180.0f) 
                        delta += 360.0f;
                    
                    multi_angle_data_[i].total_angle += delta;
                    this->unit_data_[i].add_angle = delta;
                }
            }
            
            multi_angle_data_[i].last_angle = angle_deg;
            this->unit_data_[i].last_angle = angle_deg;
        }

        ClassicCan::Frame msd{};

    public:
        /**
            * @brief 解析CAN数据
            */
        void Parse(const ClassicCan::ICanPort &source, const ClassicCan::Frame &frame,
                   uint32_t received_ms) override
        {
            if (frame.dlc != 8U || frame.is_extended_id || frame.is_remote_frame || !ClassicCan::valid(frame))
                return;
            // 只有状态 2 和运动控制回包包含电流、速度及编码器位置。
            // 使能、停止、清错等应答不能更新运动反馈和多圈角度。
            const uint8_t command = frame.data[0];
            if (command != 0x9CU && (command < 0xA1U || command > 0xA8U))
                return;
            for (uint8_t i = 0; i < N; ++i)
            {
                const auto &route = routes_[i];
                if (route.port == &source && route.valid_ids() && frame.id == route.receive_id)
                {
                    const uint8_t* pData = frame.data;
                        
                    feedback_[i].cmd = pData[0];
                    feedback_[i].temperature = pData[1];
                    feedback_[i].current = (int16_t)((pData[3] << 8) | pData[2]);
                    feedback_[i].velocity = (int16_t)((pData[5] << 8) | pData[4]);
                    feedback_[i].angle = (uint16_t)((pData[7] << 8) | pData[6]);

                    Configure(i);
                    this->updateTimestamp(i + 1, received_ms);
                }
            }
        }

        // 槽号同时选择物理端口和发送 ID。
        ClassicCan::TxResult sendCAN(uint8_t slot)
        {
            if (!this->valid_slot(slot))
                return ClassicCan::TxResult::InvalidFrame;
            const auto &route = routes_[slot - 1];
            if (!route.valid_ids())
                return ClassicCan::TxResult::InvalidFrame;
            if (route.port == nullptr)
                return ClassicCan::TxResult::NotStarted;
            ClassicCan::Frame frame = msd;
            frame.id = route.transmit_id;
            frame.dlc = sizeof(frame.data);
            return route.port->send_classic(frame);
        }

       /**
        * @brief LK电机的位置控制方法
        */
        ClassicCan::TxResult ctrl_Position(uint8_t slot, int32_t angle, uint16_t speed)
        {
            if (!this->valid_slot(slot)) return ClassicCan::TxResult::InvalidFrame;
            const uint32_t encoder_value = static_cast<uint32_t>(angle) * 100U;

            std::memset(msd.data, 0, sizeof(msd.data));
            msd.data[0] = 0xA4;
            msd.data[2] = speed & 0xFF;
            msd.data[3] = (speed >> 8) & 0xFF;
            msd.data[4] = encoder_value & 0xFF;
            msd.data[5] = (encoder_value >> 8) & 0xFF;
            msd.data[6] = (encoder_value >> 16) & 0xFF;
            msd.data[7] = (encoder_value >> 24) & 0xFF;

            return sendCAN(slot);
        }

       /**
        * @brief LK电机的扭矩控制方法
        */
        ClassicCan::TxResult ctrl_Torque(uint8_t slot, int16_t torque)
        {
            if (!this->valid_slot(slot)) return ClassicCan::TxResult::InvalidFrame;

            if (torque > 2048) torque = 2048;
            if (torque < -2048) torque = -2048;

            std::memset(msd.data, 0, sizeof(msd.data));
            msd.data[0] = 0xA1;
            msd.data[4] = torque & 0xFF;
            msd.data[5] = (torque >> 8) & 0xFF;

            return sendCAN(slot);
        }

       /**
        * @brief 使能LK电机
        */
        ClassicCan::TxResult On(uint8_t slot)
        {
            if (!this->valid_slot(slot)) return ClassicCan::TxResult::InvalidFrame;

            std::memset(msd.data, 0, sizeof(msd.data));
            msd.data[0] = 0x88;
            return sendCAN(slot);
        }

       /**
        * @brief 失能LK电机
        */
        ClassicCan::TxResult Off(uint8_t slot)
        {
            if (!this->valid_slot(slot)) return ClassicCan::TxResult::InvalidFrame;

            std::memset(msd.data, 0, sizeof(msd.data));
            msd.data[0] = 0x81;
            return sendCAN(slot);
        }

       /**
        * @brief 清除LK电机错误
        */
        ClassicCan::TxResult ClearErr(uint8_t slot)
        {
            if (!this->valid_slot(slot)) return ClassicCan::TxResult::InvalidFrame;

            std::memset(msd.data, 0, sizeof(msd.data));
            msd.data[0] = 0x9B;
            return sendCAN(slot);
        }

       /**
        * @brief 获取多圈角度
        */
       float getMultiAngle(uint8_t id)
       {
           if (id < 1 || id > N) return 0.0f;
           return multi_angle_data_[id - 1].total_angle;
       }

       /**
        * @brief 设置是否允许累计多圈角度
        */
       void setAllowAccumulate(uint8_t id, bool allow)
       {
           if (id < 1 || id > N) return;
           multi_angle_data_[id - 1].allow_accumulate = allow;
       }

       /**
        * @brief 获取是否允许累计多圈角度
        */
       bool getAllowAccumulate(uint8_t id)
       {
           if (id < 1 || id > N) return false;
           return multi_angle_data_[id - 1].allow_accumulate;
       }

   protected:
       Route routes_[N];
       LkMotorFeedback feedback_[N];
       Parameters params_;
       MultiAngleData multi_angle_data_[N];
   };

   /**
    * @brief LK4005电机类
    */
   template <uint8_t N> 
   class LK4005 : public LkMotorBase<N>
   {
   public:
       explicit LK4005(const Route (&routes)[N])
           : LkMotorBase<N>(routes,
                           Parameters(10.0f,     // 减速比
                                    0.06f,      // 扭矩常数
                                    4096.0f,    // 最大反馈电流
                                    2.7f,       // 最大电流 
                                    65536.0f))  // 编码器分辨率
       {
       }
   };

} // namespace BSP::Motor::LK

#endif // LK_MOTOR_HPP
