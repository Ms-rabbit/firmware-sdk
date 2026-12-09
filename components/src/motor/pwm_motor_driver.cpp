#include "sdk/motor/pwm_motor_driver.hpp"
#include "plat/base/time_wrap.hpp"

namespace sdk::motor {

InitResult PwmMotorDriver::init() noexcept
{
    if (!PwmMotorHw_IsValid(&hw_) || cfg_.full_scale_cmd <= 0) {
        return InitResult::ParamInvalid;
    }
    if (hw_.init != nullptr && !hw_.init(ctx_)) {
        return InitResult::BusInitFailed;
    }

    applied_duty_permille_ = 0U;
    applied_forward_       = !cfg_.invert_direction;
    hw_.set_duty_permille(ctx_, 0U);
    hw_.set_direction(ctx_, applied_forward_);
    hw_.set_enable(ctx_, false);

    state_              = ControlState::Standby;
    motor_state_        = MotorState{};
    motor_state_.online = true;
    initialized_        = true;
    return InitResult::Success;
}

void PwmMotorDriver::poll(uint32_t now_ms) noexcept
{
    if (!initialized_) {
        return;
    }

    last_poll_ms_             = now_ms;
    motor_state_.timestamp_ms = now_ms;

    if (state_ == ControlState::Running && cfg_.watchdog_timeout_ms > 0U) {
        if (plat::base::isExpired(now_ms, last_cmd_ms_, cfg_.watchdog_timeout_ms)) {
            applied_duty_permille_ = 0U;
            hw_.set_duty_permille(ctx_, 0U);
            hw_.set_enable(ctx_, false);
            motor_state_.error_code = static_cast<uint8_t>(MotorFault::WatchdogTimeout);
            state_                  = ControlState::Fault;
        }
    }
}

void PwmMotorDriver::applySignedOutput(int32_t signed_cmd) noexcept
{
    const bool    raw_forward = (signed_cmd >= 0);
    const bool    pin_forward = cfg_.invert_direction ? !raw_forward : raw_forward;
    const int64_t abs_cmd     = (signed_cmd >= 0) ? static_cast<int64_t>(signed_cmd) : -static_cast<int64_t>(signed_cmd);
    const int64_t scaled      = (abs_cmd * 1000LL) / static_cast<int64_t>(cfg_.full_scale_cmd);
    const uint16_t max_duty   = (cfg_.max_duty_permille > 1000U) ? 1000U : cfg_.max_duty_permille;
    const uint16_t duty       = (scaled >= static_cast<int64_t>(max_duty)) ? max_duty : static_cast<uint16_t>(scaled);

    applied_forward_       = pin_forward;
    applied_duty_permille_ = duty;
    hw_.set_direction(ctx_, pin_forward);
    hw_.set_duty_permille(ctx_, duty);
}

SendResult PwmMotorDriver::enable() noexcept
{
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
    state_       = ControlState::Enabled;
    return SendResult::Queued;
}

SendResult PwmMotorDriver::disable() noexcept
{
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

SendResult PwmMotorDriver::stop() noexcept
{
    if (!initialized_) {
        return SendResult::NotReady;
    }
    applied_duty_permille_ = 0U;
    hw_.set_duty_permille(ctx_, 0U);
    hw_.set_enable(ctx_, false);
    if (state_ != ControlState::Fault) {
        state_ = ControlState::Stop;
    }
    return SendResult::Queued;
}

SendResult PwmMotorDriver::clearFault() noexcept
{
    if (!initialized_) {
        return SendResult::NotReady;
    }
    motor_state_.error_code = 0U;
    state_                  = ControlState::Standby;
    return SendResult::Queued;
}

SendResult PwmMotorDriver::submit(const Command& cmd) noexcept
{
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

    int32_t effort = 0;
    switch (cmd.mode) {
    case ControlMode::Current:
        effort = cmd.current_ma;
        break;
    case ControlMode::Velocity:
        effort = cmd.velocity_urad_s;
        break;
    case ControlMode::Position:
        effort = cmd.position_urad;
        break;
    default:
        return SendResult::ParamError;
    }

    applySignedOutput(effort);
    motor_state_.current_ma = effort;
    last_cmd_ms_            = last_poll_ms_;
    state_                  = ControlState::Running;
    return SendResult::Queued;
}

bool PwmMotorDriver::readState(MotorState& out) const noexcept
{
    if (!initialized_) {
        return false;
    }
    out = motor_state_;
    return true;
}

} // namespace sdk::motor
