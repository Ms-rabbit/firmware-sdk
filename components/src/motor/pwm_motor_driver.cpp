/*!
    \file       pwm_motor_driver.cpp
    \brief      通用开环 PWM + DIR 电机驱动实现（含换向先归零、可选主动刹车与看门狗保护）
*/
#include "sdk/motor/pwm_motor_driver.hpp"
#include "plat/base/time_wrap.hpp"

namespace sdk::motor {

/*! \brief 校验配置与硬件操作表，将占空比归零并关闭使能脚 */
InitResult PwmMotorDriver::init() noexcept {
    if (!PwmMotorHw_IsValid(&hw_) || cfg_.full_scale_cmd <= 0) {
        return InitResult::ParamInvalid;
    }
    if (hw_.init != nullptr && !hw_.init(ctx_)) {
        return InitResult::BusInitFailed;
    }

    applied_duty_permille_ = 0U;
    applied_forward_ = !cfg_.invert_direction;
    hw_.set_duty_permille(ctx_, 0U);
    hw_.set_direction(ctx_, applied_forward_);
    hw_.set_enable(ctx_, false);

    state_ = ControlState::Standby;
    motor_state_ = MotorState{};
    motor_state_.online = true;
    initialized_ = true;
    return InitResult::Success;
}

/*! \brief 刷新时间戳并执行指令看门狗超时检测，超时自动切断功率输出 */
void PwmMotorDriver::poll(uint32_t now_ms) noexcept {
    if (!initialized_) {
        return;
    }

    last_poll_ms_ = now_ms;
    motor_state_.timestamp_ms = now_ms;

    if (state_ == ControlState::Running && cfg_.watchdog_timeout_ms > 0U) {
        if (plat::base::isExpired(now_ms, last_cmd_ms_, cfg_.watchdog_timeout_ms)) {
            applied_duty_permille_ = 0U;
            hw_.set_duty_permille(ctx_, 0U);
            hw_.set_enable(ctx_, false);
            motor_state_.error_code = static_cast<uint8_t>(MotorFault::WatchdogTimeout);
            state_ = ControlState::Fault;
        }
    }
}

/*! \brief 将有符号努力值换算为方向与限幅占空比，换向时先归零占空比再切方向脚 */
void PwmMotorDriver::applySignedOutput(int32_t signed_cmd) noexcept {
    const bool raw_forward = (signed_cmd >= 0);
    const bool pin_forward = cfg_.invert_direction ? !raw_forward : raw_forward;
    const int64_t abs_cmd =
        (signed_cmd >= 0) ? static_cast<int64_t>(signed_cmd) : -static_cast<int64_t>(signed_cmd);
    const int64_t scaled = (abs_cmd * 1000LL) / static_cast<int64_t>(cfg_.full_scale_cmd);
    const uint16_t max_duty = (cfg_.max_duty_permille > 1000U) ? 1000U : cfg_.max_duty_permille;
    const uint16_t duty =
        (scaled >= static_cast<int64_t>(max_duty)) ? max_duty : static_cast<uint16_t>(scaled);

    /* 换向保护：若之前有非零占空比且方向发生翻转，先归零占空比再切换方向引脚 */
    if ((applied_duty_permille_ > 0U) && (pin_forward != applied_forward_)) {
        hw_.set_duty_permille(ctx_, 0U);
    }

    applied_forward_ = pin_forward;
    applied_duty_permille_ = duty;
    hw_.set_direction(ctx_, pin_forward);
    hw_.set_duty_permille(ctx_, duty);
}

/*! \brief 清零占空比后使能功率级，进入 Enabled 状态 */
SendResult PwmMotorDriver::enable() noexcept {
    if (!initialized_) {
        return SendResult::NotReady;
    }
    if (state_ == ControlState::Fault) {
        return SendResult::Blocked;
    }
    applied_duty_permille_ = 0U;
    hw_.set_duty_permille(ctx_, 0U);
    hw_.set_enable(ctx_, true);
    last_cmd_ms_ = last_poll_ms_;
    state_ = ControlState::Enabled;
    return SendResult::Queued;
}

/*! \brief 清零占空比并关断功率级（滑行卸力） */
SendResult PwmMotorDriver::disable() noexcept {
    if (!initialized_) {
        return SendResult::NotReady;
    }
    applied_duty_permille_ = 0U;
    hw_.set_duty_permille(ctx_, 0U);
    hw_.set_enable(ctx_, false);
    if (state_ != ControlState::Fault) {
        state_ = ControlState::Standby;
    }
    return SendResult::Queued;
}

/*! \brief 清零占空比并调用可选主动刹车回调（无 brake 回调时回退为关断使能） */
SendResult PwmMotorDriver::stop() noexcept {
    if (!initialized_) {
        return SendResult::NotReady;
    }
    applied_duty_permille_ = 0U;
    hw_.set_duty_permille(ctx_, 0U);
    if (hw_.brake != nullptr) {
        hw_.brake(ctx_);
    } else {
        hw_.set_enable(ctx_, false);
    }
    if (state_ != ControlState::Fault) {
        state_ = ControlState::Stop;
    }
    return SendResult::Queued;
}

/*! \brief 清除故障码并恢复至 Standby 待机态 */
SendResult PwmMotorDriver::clearFault() noexcept {
    if (!initialized_) {
        return SendResult::NotReady;
    }
    motor_state_.error_code = 0U;
    state_ = ControlState::Standby;
    return SendResult::Queued;
}

/*! \brief 下发开环力矩/占空比努力值（仅支持 ControlMode::Current） */
SendResult PwmMotorDriver::submit(const Command &cmd) noexcept {
    if (!initialized_) {
        return SendResult::NotReady;
    }
    if (state_ == ControlState::Fault || state_ == ControlState::Stop) {
        return SendResult::Blocked;
    }
    if (state_ == ControlState::Standby) {
        return SendResult::NotReady;
    }
    if (cmd.deadline_ms != 0U && plat::base::isTimeDue(last_poll_ms_, cmd.deadline_ms)) {
        return SendResult::Expired;
    }

    /* 开环 PWM 仅接受 Current（努力值/占空比）模式，拒绝不支持的位置/速度闭环模式 */
    if (cmd.mode != ControlMode::Current) {
        return SendResult::ParamError;
    }

    applySignedOutput(cmd.current_ma);
    last_cmd_ms_ = last_poll_ms_;
    state_ = ControlState::Running;
    return SendResult::Queued;
}

/*! \brief 读取电机状态快照（开环无实测电流，不伪造 current_ma） */
bool PwmMotorDriver::readState(MotorState &out) const noexcept {
    if (!initialized_) {
        return false;
    }
    out = motor_state_;
    return true;
}

}  // namespace sdk::motor
