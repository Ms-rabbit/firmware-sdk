/*!
    \file       pwm_motor_driver.hpp
    \brief      通用 PWM + DIR 电机纯 C++17 多实例驱动（实现 IMotorDriver 接口）
    \details    支持方向反相配置、占空比上限钳位、指令超时自动看门狗停机与安全卸力关断。
*/
#pragma once

#include "sdk/motor/motor_driver.hpp"
#include "sdk/motor/pwm_motor_hw.h"
#include <cstdint>

namespace sdk::motor {

struct PwmMotorConfig {
    uint16_t max_duty_permille{1000U}; /*!< 最大允许占空比 (0..1000) */
    int32_t  full_scale_cmd{1000};     /*!< 满占空比对应的输入指令量纲（默认 1000 mA / 1000 单位） */
    bool     invert_direction{false};  /*!< 是否硬件反相方向引脚 */
    uint32_t watchdog_timeout_ms{0U};  /*!< 指令超时自动归零时间 (ms)，0 表示关闭看门狗 */
};

class PwmMotorDriver final : public IMotorDriver {
public:
    explicit PwmMotorDriver(const PwmMotorHwOps_t& hw_ops,
                            void*                  hw_ctx = nullptr,
                            const PwmMotorConfig&  cfg    = PwmMotorConfig{}) noexcept
        : hw_(hw_ops),
          ctx_(hw_ctx),
          cfg_(cfg)
    {
    }

    ~PwmMotorDriver() noexcept override = default;

    PwmMotorDriver(const PwmMotorDriver&)            = delete;
    PwmMotorDriver& operator=(const PwmMotorDriver&) = delete;
    PwmMotorDriver(PwmMotorDriver&&)                 = delete;
    PwmMotorDriver& operator=(PwmMotorDriver&&)      = delete;

    /* 1. IMotorDriver 接口 */
    InitResult   init() noexcept override;
    void         poll(uint32_t now_ms) noexcept override;
    SendResult   submit(const Command& cmd) noexcept override;
    SendResult   enable() noexcept override;
    SendResult   disable() noexcept override;
    SendResult   stop() noexcept override;
    SendResult   clearFault() noexcept override;
    bool         readState(MotorState& out) const noexcept override;
    ControlState controlState() const noexcept override { return state_; }
    bool         isOnline() const noexcept override { return initialized_ && state_ != ControlState::Fault; }

    /* 2. 查询当前输出状态 */
    uint16_t appliedDutyPermille() const noexcept { return applied_duty_permille_; }
    bool     appliedForward() const noexcept { return applied_forward_; }

private:
    void applySignedOutput(int32_t signed_cmd) noexcept;

    const PwmMotorHwOps_t& hw_;
    void*                  ctx_{nullptr};
    PwmMotorConfig         cfg_{};

    ControlState state_{ControlState::Standby};
    MotorState   motor_state_{};
    uint32_t     last_cmd_ms_{0U};
    uint32_t     last_poll_ms_{0U};
    uint16_t     applied_duty_permille_{0U};
    bool         applied_forward_{true};
    bool         initialized_{false};
};

} // namespace sdk::motor
