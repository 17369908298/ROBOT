#ifndef MOTOR_BASE_HPP
#define MOTOR_BASE_HPP

#pragma once

#include "../../../../../shared/classic_can.hpp"

namespace BSP::Motor
{
    namespace ClassicCan = HAL::ClassicCan;

    // 默认保持双精度；需要单精度存储和运算的驱动可显式选择 float。
    template <uint8_t N, typename ValueType = double> class MotorBase
    {
    protected:
        struct UnitData
        {
            ValueType angle_Deg; // 单位度角度
            ValueType angle_Rad; // 单位弧度角度

            ValueType velocity_Rad; // 单位弧度速度
            ValueType velocity_Rpm; // 单位rpm

            ValueType current_A;     // 单位安培
            ValueType torque_Nm;     // 单位牛米
            ValueType temperature_C; // 单位摄氏度

            ValueType last_angle;  // 上一次位置
            ValueType add_angle;   // 增量位置
        };

        // 国际单位数据
        UnitData unit_data_[N]{};
        uint32_t feedback_tick_[N]{};
        // 首帧反馈前保持离线，接收时间为 0 也可以是有效反馈。
        bool feedback_received_[N]{};
        virtual void Parse(const ClassicCan::ICanPort &source, const ClassicCan::Frame &frame,
                           uint32_t received_ms) = 0;
        bool is_Enable = false;

        static constexpr bool valid_slot(uint8_t slot) { return slot > 0 && slot <= N; }

        void updateTimestamp(uint8_t slot, uint32_t received_ms)
        {
            feedback_tick_[slot - 1] = received_ms;
            feedback_received_[slot - 1] = true;
        }

    public:
        explicit MotorBase(uint32_t feedback_timeout_ms = 100) : feedback_timeout_ms_(feedback_timeout_ms) {}

        bool isConnectedAt(uint8_t slot, uint32_t now_ms) const
        {
            return hasFeedback(slot) && uint32_t(now_ms - feedback_tick_[slot - 1]) < feedback_timeout_ms_;
        }

        /**
         * @brief 获取角度
         *
         * @param id can的id号，电机id - 初始id，例如3508的id为0x201，初始id为0x200，则id为0x201 -
         * 0x200，也就是1,
         * @return float
         */
        uint32_t getFeedbackTick(uint8_t id) const { return valid_slot(id) ? feedback_tick_[id - 1] : 0U; }
        bool hasFeedback(uint8_t id) const { return valid_slot(id) && feedback_received_[id - 1]; }
        float getAngleDeg(uint8_t id)
        {
            return valid_slot(id) ? this->unit_data_[id - 1].angle_Deg : 0.0f;
        }

        /**
         * @brief 获取弧度
         *
         * @param id can的id号，电机id - 初始id，例如3508的id为0x201，初始id为0x200，则id为0x201 - 0x200，也就是1,
         * @return float
         */
        float getAngleRad(uint8_t id)
        {
            return valid_slot(id) ? this->unit_data_[id - 1].angle_Rad : 0.0f;
        }

        /**
         * @brief 获取上一次角度
         *
         * @param id CAN id
         * @return float
         */
        float getLastAngleDeg(uint8_t id)
        {
            return valid_slot(id) ? this->unit_data_[id - 1].last_angle : 0.0f;
        }

        /**
         * @brief 获取增量角度
         *
         * @param id CAN id
         * @return float
         */
        float getAddAngleDeg(uint8_t id)
        {
            return valid_slot(id) ? this->unit_data_[id - 1].add_angle : 0.0f;
        }

        /**
         * @brief 获取增量弧度
         *
         * @param id CAN id
         * @return float
         */
        float getAddAngleRad(uint8_t id)
        {
            // 内部累计值以度保存；仅在读取时转为 rad，保留多圈累计量。
            return valid_slot(id) ? this->unit_data_[id - 1].add_angle *
                                        static_cast<ValueType>(3.14159265358979323846 / 180.0)
                                  : 0.0f;
        }

        /**
         * @brief 获取速度    单位：(rad/s)
         * 这里是输出轴的速度，而不是转子速度
         * @param id CAN id
         * @return float
         */
        float getVelocityRads(uint8_t id)
        {
            return valid_slot(id) ? this->unit_data_[id - 1].velocity_Rad : 0.0f;
        }

        /**
         * @brief 获取速度    单位：(rpm)
         * 这里转子速度，不是输出轴的
         * @param id CAN id
         * @return float
         */
        float getVelocityRpm(uint8_t id)
        {
            return valid_slot(id) ? this->unit_data_[id - 1].velocity_Rpm : 0.0f;
        }

        /**
         * @brief 获取电流值    单位：(A)
         *
         * @param id CAN id
         * @return float
         */
        float getCurrent(uint8_t id)
        {
            return valid_slot(id) ? this->unit_data_[id - 1].current_A : 0.0f;
        }

        /**
         * @brief 获取力矩    单位：(Nm)
         *
         * @param id CAN id
         * @return float
         */
        float getTorque(uint8_t id)
        {
            return valid_slot(id) ? this->unit_data_[id - 1].torque_Nm : 0.0f;
        }

        /**
         * @brief 获取温度    单位：(°)
         *
         * @param id CAN id
         * @return float
         */
        float getTemperature(uint8_t id)
        {
            return valid_slot(id) ? this->unit_data_[id - 1].temperature_C : 0.0f;
        }

        /**
         * @brief 获取掉线的电机编号
         *
         * @return 掉线的电机编号（1-N），如果都在线则返回0
         */
        uint8_t getOfflineStatus(uint32_t now_ms) const
        {
            for (uint8_t i = 0; i < N; i++)
            {
                if (!isConnectedAt(i + 1, now_ms))
                {
                    return i + 1; // 返回掉线电机的编号（从1开始计数）
                }
            }

            return 0; // 所有电机都在线
        }

        /**
         * @brief 获取电机使能状态
         *
         * @return true 电机使能
         * @return false 电机失能
         */
        bool getIsenable()
        {
            return this->is_Enable;
        }

        /**
         * @brief 设置电机使能状态
         * @param is_Enable true:使能  false:失能
         */
        void setIsenable(bool is_Enable)
        {
            this->is_Enable = is_Enable;
        }

    private:
        const uint32_t feedback_timeout_ms_;
    };
} // namespace BSP::Motor

#endif
