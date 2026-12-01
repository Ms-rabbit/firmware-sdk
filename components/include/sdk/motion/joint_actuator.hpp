/*!
    \file       joint_actuator.hpp
    \brief      单轴关节执行器编排（生命周期转发 + 序号门 + 目标超时保持 + 外环流水线）
    \details    1. 不重复造状态机：使能/失能/停机/清故障生命周期完全归属 IMotorDriver；
                2. 统一维护物理软限位与速度上限单一真值源（以 JointConfig 自动同步至 JointController）；
                3. 支持双编码器轴（tick(now_ms, enc)）与纯电机轴（tick(now_ms)）；
                4. 支持未标定时的安全开环位置控制，以及标零/模式切换/超时保持全过程无扰防跳变。
*/
#pragma once

#include "sdk/encoder/encoder.hpp"
#include "sdk/motion/joint.hpp"
#include "sdk/motion/joint_controller.hpp"
#include "sdk/motion/joint_types.hpp"
#include "sdk/motor/motor_driver.hpp"
#include "sdk/motor/motor_types.hpp"
#include <cstdint>

namespace sdk::motion {

class JointActuator final {
public:
    JointActuator(sdk::motor::IMotorDriver& driver, const JointConfig& cfg) noexcept;
    JointActuator(sdk::motor::IMotorDriver&    driver,
                  const JointConfig&           cfg,
                  const JointControllerConfig& ctrl_cfg) noexcept;

    JointActuator(const JointActuator&)            = delete;
    JointActuator& operator=(const JointActuator&) = delete;

    /* =====================================================================
     * 生命周期：直接转发至 IMotorDriver
     * ===================================================================== */
    sdk::motor::SendResult enable() noexcept { return driver_.enable(); }
    sdk::motor::SendResult disable() noexcept { return driver_.disable(); }
    sdk::motor::SendResult stop() noexcept { return driver_.stop(); }
    sdk::motor::SendResult reset() noexcept { return driver_.clearFault(); }

    /* =====================================================================
     * 关节指令入口：活跃态检查 + 16 位序号半窗去重 + 参数校验
     * ===================================================================== */
    sdk::motor::SendResult target(const JointCommand& cmd, uint16_t seq, uint32_t now_ms) noexcept;

    /* =====================================================================
     * 每拍流水线：读电机 -> Joint::update -> JointController -> toMotorCommand -> submit
     * ===================================================================== */
    void tick(uint32_t now_ms, const sdk::encoder::EncoderReading& enc) noexcept;

    /*! \brief 纯电机轴（use_external_encoder = false）便捷周期入口 */
    void tick(uint32_t now_ms) noexcept;

    /* =====================================================================
     * 标零与配置（自动维持 Joint 与 JointController 限位一致与无扰切换）
     * ===================================================================== */
    bool calibrateZero() noexcept;
    bool setConfig(const JointConfig& cfg) noexcept;
    bool setDirection(int8_t dir) noexcept;
    bool setControllerConfig(const JointControllerConfig& cfg) noexcept;

    /* =====================================================================
     * 只读状态与诊断观测
     * ===================================================================== */
    sdk::motor::ControlState     controlState() const noexcept { return driver_.controlState(); }
    bool                         isOnline() const noexcept { return driver_.isOnline(); }
    const JointState&            state() const noexcept { return joint_.state(); }
    JointFault                   fault() const noexcept { return joint_.state().fault; }
    const JointConfig&           config() const noexcept { return joint_.config(); }
    const Joint&                 joint() const noexcept { return joint_; }
    const JointController&       controller() const noexcept { return controller_; }
    const JointControllerOutput& lastControllerOutput() const noexcept { return last_ctrl_out_; }

private:
    bool isTargetFresh(uint32_t now_ms) const noexcept;
    void applyJointLimitsToControllerConfig(JointControllerConfig& cc) const noexcept;
    void syncControllerLimits() noexcept;

    sdk::motor::IMotorDriver& driver_;
    Joint                     joint_;
    JointController           controller_;

    JointCommand          active_cmd_{};
    JointControllerOutput last_ctrl_out_{};
    float                 requested_max_vel_rpm_{30.0f};
    uint16_t              last_seq_{0U};
    uint32_t              generation_{0U};
    bool                  has_target_{false};
    bool                  has_seq_{false};
    bool                  was_active_{false};
    bool                  last_used_position_loop_{false};
};

} // namespace sdk::motion
