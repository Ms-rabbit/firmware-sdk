#include "sdk/motor/tmc6460_motor_driver.hpp"
#include "plat/base/time_wrap.hpp"

namespace sdk::motor {

namespace {

constexpr uint32_t kModeStopped  = 0U;
constexpr uint32_t kModeTorque   = 1U;
constexpr uint32_t kModeVelocity = 2U;
constexpr uint32_t kModePosition = 3U;

int32_t clampI32(int32_t val, int32_t limit) noexcept
{
    if (limit <= 0) {
        return 0;
    }
    if (val > limit) {
        return limit;
    }
    if (val < -limit) {
        return -limit;
    }
    return val;
}

} // namespace

bool Tmc6460MotorDriver::readRegister(uint16_t addr, uint32_t& out_val) noexcept
{
    if (!Tmc6460Hw_IsValid(&hw_)) {
        return false;
    }

    uint8_t frame[6] = {
        static_cast<uint8_t>((addr >> 8U) & 0x7FU),
        static_cast<uint8_t>(addr & 0xFFU),
        0U,
        0U,
        0U,
        0U,
    };

    const bool ok = hw_.spi_transfer(ctx_, frame, sizeof(frame));
    recordCommResult(ok);
    if (!ok) {
        return false;
    }

    out_val = (static_cast<uint32_t>(frame[2]) << 24U) |
              (static_cast<uint32_t>(frame[3]) << 16U) |
              (static_cast<uint32_t>(frame[4]) << 8U) |
              static_cast<uint32_t>(frame[5]);
    return true;
}

bool Tmc6460MotorDriver::writeRegister(uint16_t addr, uint32_t value) noexcept
{
    if (!Tmc6460Hw_IsValid(&hw_)) {
        return false;
    }

    uint8_t frame[6] = {
        static_cast<uint8_t>(0x80U | ((addr >> 8U) & 0x7FU)),
        static_cast<uint8_t>(addr & 0xFFU),
        static_cast<uint8_t>((value >> 24U) & 0xFFU),
        static_cast<uint8_t>((value >> 16U) & 0xFFU),
        static_cast<uint8_t>((value >> 8U) & 0xFFU),
        static_cast<uint8_t>(value & 0xFFU),
    };

    const bool ok = hw_.spi_transfer(ctx_, frame, sizeof(frame));
    recordCommResult(ok);
    return ok;
}

void Tmc6460MotorDriver::recordCommResult(bool ok) noexcept
{
    const uint8_t threshold = (cfg_.max_comm_errors == 0U) ? 1U : cfg_.max_comm_errors;
    if (ok) {
        comm_err_cnt_       = 0U;
        motor_state_.online = true;
    } else {
        if (comm_err_cnt_ < 255U) {
            ++comm_err_cnt_;
        }
        if (comm_err_cnt_ >= threshold) {
            motor_state_.online     = false;
            motor_state_.error_code = static_cast<uint8_t>(MotorFault::Offline);
            state_                  = ControlState::Fault;
            if (hw_.set_enable_pin != nullptr) {
                hw_.set_enable_pin(ctx_, false);
            }
        }
    }
}

InitResult Tmc6460MotorDriver::init() noexcept
{
    if (!Tmc6460Hw_IsValid(&hw_)) {
        return InitResult::ParamInvalid;
    }
    if (hw_.init != nullptr && !hw_.init(ctx_)) {
        return InitResult::BusInitFailed;
    }

    comm_err_cnt_ = 0U;
    state_        = ControlState::Standby;
    motor_state_  = MotorState{};

    if (hw_.set_enable_pin != nullptr) {
        hw_.set_enable_pin(ctx_, false);
    }

    uint32_t id = 0U;
    if (!readRegister(tmc6460_reg::kChipId, id)) {
        return InitResult::HardwareFault;
    }
    chip_id_ = id;
    if (cfg_.expected_chip_id != 0U && id != cfg_.expected_chip_id) {
        state_                  = ControlState::Fault;
        motor_state_.error_code = static_cast<uint8_t>(MotorFault::DriverFault);
        return InitResult::HardwareFault;
    }

    if (!writeRegister(tmc6460_reg::kMccMotionMode, kModeStopped)) {
        return InitResult::HardwareFault;
    }

    initialized_        = true;
    motor_state_.online = true;
    return InitResult::Success;
}

void Tmc6460MotorDriver::poll(uint32_t now_ms) noexcept
{
    if (!initialized_) {
        return;
    }

    uint32_t pos_raw  = 0U;
    uint32_t vel_raw  = 0U;
    uint32_t curr_raw = 0U;

    if (readRegister(tmc6460_reg::kFocActualPos, pos_raw) &&
        readRegister(tmc6460_reg::kFocActualVel, vel_raw) &&
        readRegister(tmc6460_reg::kFocActualCurr, curr_raw)) {
        motor_state_.angle_urad      = static_cast<int32_t>(pos_raw);
        motor_state_.velocity_urad_s = static_cast<int32_t>(vel_raw);
        motor_state_.current_ma      = static_cast<int32_t>(curr_raw);
        motor_state_.timestamp_ms    = now_ms;
    }
}

SendResult Tmc6460MotorDriver::enable() noexcept
{
    if (!initialized_) {
        return SendResult::NotReady;
    }
    if (state_ == ControlState::Fault) {
        return SendResult::Blocked;
    }
    if (hw_.set_enable_pin != nullptr) {
        hw_.set_enable_pin(ctx_, true);
    }
    state_ = ControlState::Enabled;
    return SendResult::Queued;
}

SendResult Tmc6460MotorDriver::disable() noexcept
{
    if (!initialized_) {
        return SendResult::NotReady;
    }
    (void)writeRegister(tmc6460_reg::kMccMotionMode, kModeStopped);
    if (hw_.set_enable_pin != nullptr) {
        hw_.set_enable_pin(ctx_, false);
    }
    if (state_ != ControlState::Fault) {
        state_ = ControlState::Standby;
    }
    return SendResult::Queued;
}

SendResult Tmc6460MotorDriver::stop() noexcept
{
    if (!initialized_) {
        return SendResult::NotReady;
    }
    (void)writeRegister(tmc6460_reg::kFocTargetVel, 0U);
    (void)writeRegister(tmc6460_reg::kMccMotionMode, kModeStopped);
    if (hw_.set_enable_pin != nullptr) {
        hw_.set_enable_pin(ctx_, false);
    }
    if (state_ != ControlState::Fault) {
        state_ = ControlState::Stop;
    }
    return SendResult::Queued;
}

SendResult Tmc6460MotorDriver::clearFault() noexcept
{
    if (!initialized_) {
        return SendResult::NotReady;
    }
    comm_err_cnt_           = 0U;
    motor_state_.error_code = 0U;
    state_                  = ControlState::Standby;
    return SendResult::Queued;
}

SendResult Tmc6460MotorDriver::submit(const Command& cmd) noexcept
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
    if (cmd.deadline_ms != 0U && plat::base::isTimeDue(motor_state_.timestamp_ms, cmd.deadline_ms)) {
        return SendResult::Expired;
    }

    bool ok = false;
    switch (cmd.mode) {
    case ControlMode::Position:
        ok = writeRegister(tmc6460_reg::kMccMotionMode, kModePosition) &&
             writeRegister(tmc6460_reg::kFocTargetPos, static_cast<uint32_t>(cmd.position_urad));
        break;
    case ControlMode::Velocity: {
        const int32_t clamped_vel = clampI32(cmd.velocity_urad_s, cfg_.max_velocity_urad_s);
        ok = writeRegister(tmc6460_reg::kMccMotionMode, kModeVelocity) &&
             writeRegister(tmc6460_reg::kFocTargetVel, static_cast<uint32_t>(clamped_vel));
        break;
    }
    case ControlMode::Current: {
        const int32_t clamped_ma = clampI32(cmd.current_ma, cfg_.max_current_ma);
        ok = writeRegister(tmc6460_reg::kMccMotionMode, kModeTorque) &&
             writeRegister(tmc6460_reg::kFocTargetCurr, static_cast<uint32_t>(clamped_ma));
        break;
    }
    default:
        return SendResult::ParamError;
    }

    if (!ok) {
        return SendResult::Blocked;
    }

    state_ = ControlState::Running;
    return SendResult::Queued;
}

bool Tmc6460MotorDriver::readState(MotorState& out) const noexcept
{
    if (!initialized_) {
        return false;
    }
    out = motor_state_;
    return true;
}

} // namespace sdk::motor
