/*!
    \file       joint.hpp
    \brief      关节运动学与编码器融合模型（纯领域、零 I/O、零硬件接口依赖）
    \details    1. 上行：将外部编码器（可选）与电机内部状态融合为关节物理量；
                   - 双编码器轴：已标定且外编码器新鲜时由外编码器主导（支持单圈最短角回绕），
                     并持续对齐电机-关节基准偏置；外编码器超时时无缝降级至电机编码器；
                   - 纯电机轴（use_external_encoder = false）：直接以电机内部编码器作为反馈源；
                   - 未标定阶段：自动以首次在线电机位置为临时开环零点，提供连续相对关节角，
                     支持安全开环位置控制且避免坐标系跳变。
                2. 下行：将关节位置/速度/力矩指令换算为电机指令，统一施加软限位、速度与力矩裁剪，
                   并与上行公式严格互逆。
                3. 非线程安全；由单轴控制任务（或 JointActuator）单写者调用。
*/
#pragma once

#include "sdk/encoder/encoder.hpp"
#include "sdk/motion/joint_types.hpp"
#include "sdk/motor/motor_types.hpp"
#include <cstdint>

namespace sdk::motion {

class Joint final {
public:
    explicit Joint(const JointConfig& cfg) noexcept;

    Joint(const Joint&)            = delete;
    Joint& operator=(const Joint&) = delete;

    /* =====================================================================
     * 配置与标定
     * ===================================================================== */
    bool               setConfig(const JointConfig& cfg) noexcept;
    const JointConfig& config() const noexcept { return cfg_; }

    bool   setDirection(int8_t dir) noexcept;
    int8_t direction() const noexcept { return cfg_.direction; }

    /*! \brief 将当前物理位置设为关节零位（双编码器轴需外编码器有效；纯电机轴需电机在线） */
    bool    calibrateZeroAtCurrentPosition() noexcept;
    bool    isCalibrated() const noexcept { return calibrated_; }
    int32_t zeroOffsetUrad() const noexcept { return zero_offset_urad_; }
    int32_t motorJointOffsetUrad() const noexcept { return offset_motor_joint_; }

    bool supportsTorque() const noexcept { return cfg_.torque_constant_unm_per_ma > 0.0f; }

    void reset() noexcept;

    /* =====================================================================
     * 上行：编码器与电机融合
     * ===================================================================== */
    JointState update(uint32_t                          now_ms,
                      const sdk::encoder::EncoderReading& enc,
                      const sdk::motor::MotorState&       motor) noexcept;

    /* =====================================================================
     * 下行：关节指令 -> 电机指令（含软限位/速度/力矩安全裁剪）
     * ===================================================================== */
    bool toMotorCommand(const JointCommand& cmd, sdk::motor::Command& out) const noexcept;

    int32_t           clampToSoftLimits(int32_t position_urad) const noexcept;
    const JointState& state() const noexcept { return state_; }

private:
    JointConfig cfg_{};
    int32_t     zero_offset_urad_{0};      /*!< 外部编码器零位（编码器空间, urad） */
    int32_t     offset_motor_joint_{0};    /*!< 电机角相对关节零位的偏置 (urad) */
    int32_t     last_enc_urad_{0};         /*!< 最近一次有效外部编码器角 (urad) */
    bool        calibrated_{false};        /*!< 是否已完成正式标零 */
    bool        encoder_ever_seen_{false}; /*!< 是否收到过至少一次有效外部编码器读数 */
    bool        motor_offset_locked_{false}; /*!< 是否已基于在线电机锁存开环基准偏置 */
    bool        motor_seen_{false};        /*!< 是否已执行过至少一次 update() */
    JointState  state_{};
};

} // namespace sdk::motion
