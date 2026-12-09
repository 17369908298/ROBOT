#ifndef Dm_Motor_hpp
#define Dm_Motor_hpp

#pragma once
#include <cstring>
#include <cmath>
#include <limits>
#include "../MotorBase.hpp"

namespace BSP::Motor::DM
{
inline float ClampMitCommandValue(float value, float minimum, float maximum)
{
    if (!std::isfinite(value))
    {
        value = 0.0f;
    }
    if (value < minimum)
    {
        return minimum;
    }
    if (value > maximum)
    {
        return maximum;
    }
    return value;
}

inline int EncodeMitField(float value, float minimum, float maximum, int bits)
{
    value = ClampMitCommandValue(value, minimum, maximum);
    const float span = maximum - minimum;
    const int max_int = (1 << bits) - 1;
    return static_cast<int>((value - minimum) * static_cast<float>(max_int) / span);
}

inline float UnwrapNearestAngle(float bounded_angle, float reference_angle)
{
    constexpr float kPi = 3.14159265358979323846f;
    constexpr float kTwoPi = 2.0f * kPi;

    while ((bounded_angle - reference_angle) > kPi)
    {
        bounded_angle -= kTwoPi;
    }
    while ((bounded_angle - reference_angle) < -kPi)
    {
        bounded_angle += kTwoPi;
    }
    return bounded_angle;
}

enum Model
    {
        MIT = 0,
        ANGLEVELOCITY = 1,
        VELOCITY = 2
    };

    // 参数结构体定义
    struct Parameters
    {
        float P_MIN = 0.0;
        float P_MAX = 0.0;
        float V_MIN = 0.0;
        float V_MAX = 0.0;
        float T_MIN = 0.0;
        float T_MAX = 0.0;
        float KP_MIN = 0.0;
        float KP_MAX = 0.0;
        float KD_MIN = 0.0;
        float KD_MAX = 0.0;

        static constexpr uint32_t VelMode = 0x200;
        static constexpr uint32_t PosVelMode = 0x100;
        static constexpr double rad_to_deg = 1 / 0.017453292519611;

        Parameters(float pmin, float pmax, float vmin, float vmax, float tmin, float tmax, 
                   float kpmin, float kpmax, float kdmin, float kdmax)
            : P_MIN(pmin), P_MAX(pmax), V_MIN(vmin), V_MAX(vmax), 
              T_MIN(tmin), T_MAX(tmax), KP_MIN(kpmin), KP_MAX(kpmax),
              KD_MIN(kdmin), KD_MAX(kdmax)
        {
        }
    };

    /**
     * @brief 达妙电机的基类
     */
    template <uint8_t N> 
    class DMMotorBase : public MotorBase<N>
    {
    protected:
        struct alignas(uint64_t) DMMotorfeedback
        {
            uint8_t id : 4;
            uint8_t err : 4;
            uint16_t angle;
            uint16_t velocity : 12;
            uint16_t torque : 12;
            uint8_t T_Mos;
            uint8_t T_Rotor;
        };

        /**
         * @brief 构造函数
         */
        DMMotorBase(uint16_t Init_id, const uint8_t (&recv_ids)[N], const uint32_t (&send_ids)[N],
                    Parameters params,
                    ClassicCan::ICanPort *port, bool unsigned_output_encoder=false)
            : init_address(Init_id), unsigned_output_encoder_(unsigned_output_encoder), params_(params), port_(port)
        {
            for (uint8_t i = 0; i < N; ++i)
            {
                recv_idxs_[i] = recv_ids[i];
                send_idxs_[i] = send_ids[i];
            }
        }

    private:
        float uint_to_float(int x_int, float x_min, float x_max, int bits)
        {
            float span = x_max - x_min;
            float offset = x_min;
            return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
        }

        int float_to_uint(float x, float x_min, float x_max, int bits)
        {
            return EncodeMitField(x, x_min, x_max, bits);
        }

        void Configure(size_t i)
        {
            const auto &params = params_;

            // 修正：先计算 angle_Rad，再计算 angle_Deg
            this->unit_data_[i].angle_Rad = unsigned_output_encoder_
                ? feedback_[i].angle * (2.0f * 3.14159265358979323846f / 65536.0f)
                : uint_to_float(feedback_[i].angle, params.P_MIN, params.P_MAX, 16);
            this->unit_data_[i].angle_Deg = this->unit_data_[i].angle_Rad * params.rad_to_deg;

            this->unit_data_[i].velocity_Rad = uint_to_float(feedback_[i].velocity, params.V_MIN, params.V_MAX, 12);
            this->unit_data_[i].velocity_Rpm = this->unit_data_[i].velocity_Rad * 60 / (2 * 3.14159265358979323846);
            this->unit_data_[i].torque_Nm = uint_to_float(feedback_[i].torque, params.T_MIN, params.T_MAX, 12);
            this->unit_data_[i].temperature_C = feedback_[i].T_Mos;

            if (!this->feedback_received_[i]) {this->unit_data_[i].last_angle=this->unit_data_[i].angle_Deg;this->unit_data_[i].add_angle=this->unit_data_[i].angle_Deg;}
            double lastData = this->unit_data_[i].last_angle;
            double Data = this->unit_data_[i].angle_Deg;

            if (Data - lastData < -180)
                this->unit_data_[i].add_angle += (360 - lastData + Data);
            else if (Data - lastData > 180)
                this->unit_data_[i].add_angle += -(360 - Data + lastData);
            else
                this->unit_data_[i].add_angle += (Data - lastData);

            this->unit_data_[i].last_angle = Data;
        }

    public:
        /**
         * @brief 解析CAN数据
         */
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
                    const uint8_t* pData = frame.data;
                        
                    feedback_[i].id = pData[0] & 0xF;
                    feedback_[i].err = (pData[0] >> 4) & 0xF;
                    feedback_[i].angle = (pData[1] << 8) | pData[2];
                    feedback_[i].velocity = (pData[3] << 4) | (pData[4] >> 4);
                    feedback_[i].torque = ((pData[4] & 0xF) << 8) | pData[5];
                    feedback_[i].T_Mos = pData[6];
                    feedback_[i].T_Rotor = pData[7];

                    Configure(i);
                    this->updateTimestamp(i + 1, received_ms);
                }
            }
        }

        /**
         * @brief DM电机的MIT控制方法
         */
        uint8_t getError(uint8_t id) const { return this->valid_slot(id) ? feedback_[id - 1].err : 15U; }
        ClassicCan::TxResult ctrl_Mit(uint8_t id, float _pos, float _vel,
                float _KP, float _KD, float _torq)
        {
            if(!std::isfinite(_pos)||!std::isfinite(_vel)||!std::isfinite(_KP)||!std::isfinite(_KD)||!std::isfinite(_torq)) {_pos=_vel=_KP=_KD=_torq=0.0f;}
            uint16_t pos_tmp, vel_tmp, kp_tmp, kd_tmp, tor_tmp;
            pos_tmp = float_to_uint(_pos, params_.P_MIN, params_.P_MAX, 16);
            vel_tmp = float_to_uint(_vel, params_.V_MIN, params_.V_MAX, 12);
            kp_tmp = float_to_uint(_KP, params_.KP_MIN, params_.KP_MAX, 12);
            kd_tmp = float_to_uint(_KD, params_.KD_MIN, params_.KD_MAX, 12);
            tor_tmp = float_to_uint(_torq, params_.T_MIN, params_.T_MAX, 12);

            uint8_t send_data_bytes[8];
            send_data_bytes[0] = (pos_tmp >> 8);
            send_data_bytes[1] = (pos_tmp);
            send_data_bytes[2] = (vel_tmp >> 4);
            send_data_bytes[3] = ((vel_tmp & 0xF) << 4) | (kp_tmp >> 8);
            send_data_bytes[4] = kp_tmp;
            send_data_bytes[5] = (kd_tmp >> 4);
            send_data_bytes[6] = ((kd_tmp & 0xF) << 4) | (tor_tmp >> 8);
            send_data_bytes[7] = tor_tmp;

            return send_data(id, 0U, send_data_bytes);
        }

        /** @brief DM 电机位置速度控制 */
        ClassicCan::TxResult ctrl_AngleVelocity(uint8_t id, float _pos, float _vel)
        {
            uint8_t data[8];
            encode_float_le(data, _pos);
            encode_float_le(data + 4, _vel);
            return send_data(id, Parameters::PosVelMode, data);
        }

        /** @brief DM 电机速度控制 */
        ClassicCan::TxResult ctrl_Velocity(uint8_t id, float _vel)
        {
            uint8_t data[8]{};
            encode_float_le(data, _vel);
            return send_data(id, Parameters::VelMode, data);
        }

        ClassicCan::TxResult On(uint8_t id, Model mod) { return send_request(id, mod, 0xFC); }
        ClassicCan::TxResult Off(uint8_t id, Model mod) { return send_request(id, mod, 0xFD); }
        ClassicCan::TxResult ClearErr(uint8_t id, Model mod) { return send_request(id, mod, 0xFB); }

    private:
        static void encode_float_le(uint8_t *data, float value)
        {
            static_assert(sizeof(float) == sizeof(uint32_t) && std::numeric_limits<float>::is_iec559,
                          "DM position and velocity use IEEE-754 binary32");
            uint32_t bits;
            std::memcpy(&bits, &value, sizeof(bits));
            for (unsigned i = 0; i < 4; ++i)
                data[i] = static_cast<uint8_t>(bits >> (8U * i));
        }

        ClassicCan::TxResult send_data(uint8_t slot, uint32_t offset, const uint8_t (&data)[8])
        {
            if (!this->valid_slot(slot) || send_idxs_[slot - 1] > 0x7FFU - offset)
                return ClassicCan::TxResult::InvalidFrame;
            if (port_ == nullptr)
                return ClassicCan::TxResult::NotStarted;

            ClassicCan::Frame frame{};
            frame.id = offset + send_idxs_[slot - 1];
            frame.dlc = sizeof(data);
            std::memcpy(frame.data, data, sizeof(data));
            return port_->send_classic(frame);
        }

        ClassicCan::TxResult send_request(uint8_t slot, Model mode, uint8_t opcode)
        {
            const uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, opcode};
            switch (mode)
            {
            case Model::MIT: return send_data(slot, 0U, data);
            case Model::ANGLEVELOCITY: return send_data(slot, Parameters::PosVelMode, data);
            case Model::VELOCITY: return send_data(slot, Parameters::VelMode, data);
            }
            return ClassicCan::TxResult::InvalidFrame;
        }

    protected:
        const uint16_t init_address;
        uint8_t recv_idxs_[N];
        uint32_t send_idxs_[N];
        DMMotorfeedback feedback_[N]{};
        bool unsigned_output_encoder_;
        Parameters params_;
        ClassicCan::ICanPort *const port_;
    };

    /**
     * @brief J4310电机类
     */
    template <uint8_t N> 
    class J4310 : public DMMotorBase<N>
    {
    public:
        J4310(uint16_t Init_id, const uint8_t (&ids)[N], const uint32_t (&send_idxs)[N],
              ClassicCan::ICanPort *port)
            : DMMotorBase<N>(Init_id, ids, send_idxs, 
                            Parameters(-3.14159f, 3.14159f, -30.0f, 30.0f, -3.0f, 3.0f, 0.0f, 500.0f, 0.0f, 5.0f),
                            port)
        {
        }
    };

    /**
     * @brief S2325电机类
     */
    template <uint8_t N> 
    class S2325 : public DMMotorBase<N>
    {
    public:
        S2325(uint16_t Init_id, const uint8_t (&ids)[N], const uint32_t (&send_idxs)[N],
              ClassicCan::ICanPort *port)
            : DMMotorBase<N>(Init_id, ids, send_idxs,
                            Parameters(-3.14159f, 3.14159f, -50.0f, 50.0f, -10.0f, 10.0f, 0.0f, 500.0f, 0.0f, 5.0f),
                            port)
        {
        }
    };

    template <uint8_t N> 
    class J4340 : public DMMotorBase<N>
    {
    public:
        J4340(uint16_t Init_id, const uint8_t (&ids)[N], const uint32_t (&send_idxs)[N],
              ClassicCan::ICanPort *port)
            : DMMotorBase<N>(Init_id, ids, send_idxs, 
                            Parameters(-3.14f, 3.14f, -10.0f, 10.0f,
                                       -27.0f, 27.0f, 0.0f, 500.0f, 0.0f, 5.0f),
                            port)
        {
        }
    };

// Omni 2EC firmware: POS feedback is an unsigned single-turn output encoder.
    // MIT command limits match the original Omni driver, without altering legacy J4310.
    template<uint8_t N> class J4310_2EC : public DMMotorBase<N> {
    public:
        J4310_2EC(uint16_t base,const uint8_t (&rx)[N],const uint32_t (&tx)[N],ClassicCan::ICanPort *port)
        :DMMotorBase<N>(base,rx,tx,Parameters(-3.14159265358979323846f,3.14159265358979323846f,-30,30,-12.5f,12.5f,0,500,0,5),port,true){}
    };
    template<uint8_t N> class J6006_2EC : public DMMotorBase<N> {
    public:
        J6006_2EC(uint16_t base,const uint8_t (&rx)[N],const uint32_t (&tx)[N],ClassicCan::ICanPort *port)
        :DMMotorBase<N>(base,rx,tx,Parameters(-3.14159265358979323846f,3.14159265358979323846f,-30,30,-12,12,0,500,0,5),port,true){}
    };
} // namespace BSP::Motor::DM

#endif
