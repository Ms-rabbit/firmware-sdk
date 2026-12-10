/*!
    \file       pwm_motor_driver.hpp
    \brief      通用开环 PWM + DIR 电机纯 C++17 多实例驱动（实现 IMotorDriver 接口）
    \details    1. 明确为开环力矩/占空比努力值驱动：仅接受 ControlMode::Current 努力值指令，
                   拒绝不支持的 Position/Velocity 模式，且不伪造实测相电流；
                2. 支持方向反相、换向先归零保护、可选主动刹车、占空比上限钳位与看门狗停机。
*/
#pragma once

#include "sdk/motor/motor_driver.hpp"
#include "sdk/motor/pwm_motor_hw.h"
#include <cstdint>

namespace sdk::motor {

struct PwmMotorConfig {
    uint16_t max_duty_permille{1000U}; /*!< 最大允许占空比 (0..1000) */
    int32_t full_scale_cmd{1000}; /*!< 满占空比对应的输入努力值量纲 (仅用于 ControlMode::Current) */
    bool invert_direction{false}; /*!< 是否硬件反相方向引脚 */
    uint32_t watchdog_timeout_ms{0U}; /*!< 指令超时自动归零时间 (ms)，0 表示关闭看门狗 */
};

class PwmMotorDriver final : public IMotorDriver {
   public:
    explicit PwmMotorDriver(const PwmMotorHwOps_t &hw_ops, void *hw_ctx = nullptr,
                            const PwmMotorConfig &cfg = PwmMotorConfig{}) noexcept
        : hw_(hw_ops), ctx_(hw_ctx), cfg_(cfg) {}

    ~PwmMotorDriver() noexcept override = default;

    PwmMotorDriver(const PwmMotorDriver &) = delete;
    PwmMotorDriver &operator=(const PwmMotorDriver &) = delete;
    PwmMotorDriver(PwmMotorDriver &&) = delete;
    PwmMotorDriver &operator=(PwmMotorDriver &&) = delete;

    /* 1. IMotorDriver 接口 */
    /*! \brief 校验硬件表与配置，将占空比清零并关断功率输出，进入 Standby 态 */
    InitResult init() noexcept override;
    /*! \brief 刷新时间戳并检查指令看门狗超时（超时自动切断输出并进入 Fault） */
    void poll(uint32_t now_ms) noexcept override;
    /*! \brief 下发开环力矩/占空比努力值（仅接受 ControlMode::Current，拒绝位置/速度模式） */
    SendResult submit(const Command &cmd) noexcept override;
    /*! \brief 占空比清零后使能功率级，进入 Enabled 态 */
    SendResult enable() noexcept override;
    /*! \brief 占空比清零并关断功率级（滑行卸力），恢复至 Standby 态 */
    SendResult disable() noexcept override;
    /*! \brief 占空比清零并触发可选主动刹车（无 brake 回调时回退为关断使能），进入 Stop 态 */
    SendResult stop() noexcept override;
    /*! \brief 清除看门狗故障码并恢复至 Standby 态 */
    SendResult clearFault() noexcept override;
    /*! \brief 读取电机状态快照（开环无电流采样时不伪造 current_ma） */
    bool readState(MotorState &out) const noexcept override;
    /*! \brief 获取当前驱动生命周期状态机状态 */
    ControlState controlState() const noexcept override { return state_; }
    /*! \brief 查询驱动是否已初始化且未处于 Fault 状态 */
    bool isOnline() const noexcept override {
        return initialized_ && state_ != ControlState::Fault;
    }

    /* 2. 查询当前输出状态 */
    /*! \brief 获取当前已下发的 PWM 占空比千分比 (0..1000) */
    uint16_t appliedDutyPermille() const noexcept { return applied_duty_permille_; }
    /*! \brief 获取当前已下发的硬件方向引脚电平 (true: 正向) */
    bool appliedForward() const noexcept { return applied_forward_; }

   private:
    void applySignedOutput(int32_t signed_cmd) noexcept;

    const PwmMotorHwOps_t &hw_;
    void *ctx_{nullptr};
    PwmMotorConfig cfg_{};

    ControlState state_{ControlState::Standby};
    MotorState motor_state_{};
    uint32_t last_cmd_ms_{0U};
    uint32_t last_poll_ms_{0U};
    uint16_t applied_duty_permille_{0U};
    bool applied_forward_{true};
    bool initialized_{false};
};

}  // namespace sdk::motor
