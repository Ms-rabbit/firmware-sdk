/*!
    \file       tmc6460_motor_driver.cpp
    \brief      TMC6460 BLDC FOC 驱动实现（6 字节 SPI 帧、可配标度换算与状态故障检测）
*/
#include "sdk/motor/tmc6460_motor_driver.hpp"
#include "plat/base/time_wrap.hpp"
#include <cmath>
#include <limits>

namespace sdk::motor {

namespace {

constexpr uint32_t kModeStopped = 0U;
constexpr uint32_t kModeTorque = 1U;
constexpr uint32_t kModeVelocity = 2U;
constexpr uint32_t kModePosition = 3U;

int32_t clampI32(int32_t val, int32_t limit) noexcept {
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

int32_t scaleToI32(int32_t raw_val, float scale) noexcept {
    const double scaled = static_cast<double>(raw_val) * static_cast<double>(scale);
    if (!std::isfinite(scaled)) {
        return 0;
    }
    if (scaled >= static_cast<double>(std::numeric_limits<int32_t>::max())) {
        return std::numeric_limits<int32_t>::max();
    }
    if (scaled <= static_cast<double>(std::numeric_limits<int32_t>::min())) {
        return std::numeric_limits<int32_t>::min();
    }
    return static_cast<int32_t>(std::llround(scaled));
}

int32_t unscaleToI32(int32_t phys_val, float scale) noexcept {
    const double raw = static_cast<double>(phys_val) / static_cast<double>(scale);
    if (!std::isfinite(raw)) {
        return 0;
    }
    if (raw >= static_cast<double>(std::numeric_limits<int32_t>::max())) {
        return std::numeric_limits<int32_t>::max();
    }
    if (raw <= static_cast<double>(std::numeric_limits<int32_t>::min())) {
        return std::numeric_limits<int32_t>::min();
    }
    return static_cast<int32_t>(std::llround(raw));
}

bool isValidScale(float scale) noexcept {
    return std::isfinite(scale) && (scale > 0.0f);
}

}  // namespace

/*! \brief 执行 6 字节 TMC6460 SPI 读寄存器事务并解包 32-bit 数据 */
bool Tmc6460MotorDriver::readRegister(uint16_t addr, uint32_t &out_val) noexcept {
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

    out_val = (static_cast<uint32_t>(frame[2]) << 24U) | (static_cast<uint32_t>(frame[3]) << 16U) |
              (static_cast<uint32_t>(frame[4]) << 8U) | static_cast<uint32_t>(frame[5]);
    return true;
}

/*! \brief 执行 6 字节 TMC6460 SPI 写寄存器事务 */
bool Tmc6460MotorDriver::writeRegister(uint16_t addr, uint32_t value) noexcept {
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

/*! \brief 记录单次 SPI 通信结果，连续失败达到阈值时锁存 Offline Fault 并关闭使能脚 */
void Tmc6460MotorDriver::recordCommResult(bool ok) noexcept {
    const uint8_t threshold = (cfg_.max_comm_errors == 0U) ? 1U : cfg_.max_comm_errors;
    if (ok) {
        comm_err_cnt_ = 0U;
        motor_state_.online = true;
    } else {
        if (comm_err_cnt_ < 255U) {
            ++comm_err_cnt_;
        }
        if (comm_err_cnt_ >= threshold) {
            motor_state_.online = false;
            motor_state_.error_code = static_cast<uint8_t>(MotorFault::Offline);
            state_ = ControlState::Fault;
            if (hw_.set_enable_pin != nullptr) {
                hw_.set_enable_pin(ctx_, false);
            }
        }
    }
}

/*! \brief 校验标度与硬件表、核对 ChipID、写入可选 init_regs 并切入停机态 */
InitResult Tmc6460MotorDriver::init() noexcept {
    if (!Tmc6460Hw_IsValid(&hw_) || !isValidScale(cfg_.pos_scale_urad_per_count) ||
        !isValidScale(cfg_.vel_scale_urad_s_per_count) ||
        !isValidScale(cfg_.curr_scale_ma_per_count)) {
        return InitResult::ParamInvalid;
    }
    if ((cfg_.init_reg_count > 0U) && (cfg_.init_regs == nullptr)) {
        return InitResult::ParamInvalid;
    }
    if (hw_.init != nullptr && !hw_.init(ctx_)) {
        return InitResult::BusInitFailed;
    }

    comm_err_cnt_ = 0U;
    status_flags_ = 0U;
    state_ = ControlState::Standby;
    motor_state_ = MotorState{};

    if (hw_.set_enable_pin != nullptr) {
        hw_.set_enable_pin(ctx_, false);
    }

    uint32_t id = 0U;
    if (!readRegister(tmc6460_reg::kChipId, id)) {
        return InitResult::HardwareFault;
    }
    chip_id_ = id;
    if (cfg_.expected_chip_id != 0U && id != cfg_.expected_chip_id) {
        state_ = ControlState::Fault;
        motor_state_.error_code = static_cast<uint8_t>(MotorFault::DriverFault);
        return InitResult::HardwareFault;
    }

    /* 执行可选芯片参数初始化寄存器序列（极对数/编码器/PWM/电流环配置） */
    for (std::size_t i = 0U; i < cfg_.init_reg_count; ++i) {
        if (!writeRegister(cfg_.init_regs[i].addr, cfg_.init_regs[i].value)) {
            return InitResult::HardwareFault;
        }
    }

    if (!writeRegister(tmc6460_reg::kMccMotionMode, kModeStopped)) {
        return InitResult::HardwareFault;
    }

    initialized_ = true;
    motor_state_.online = true;
    return InitResult::Success;
}

/*! \brief 周期读取实际位置/速度/电流（标度换算）及 kStatusFlags 芯片故障状态 */
void Tmc6460MotorDriver::poll(uint32_t now_ms) noexcept {
    if (!initialized_) {
        return;
    }

    uint32_t pos_raw = 0U;
    uint32_t vel_raw = 0U;
    uint32_t curr_raw = 0U;

    if (readRegister(tmc6460_reg::kFocActualPos, pos_raw) &&
        readRegister(tmc6460_reg::kFocActualVel, vel_raw) &&
        readRegister(tmc6460_reg::kFocActualCurr, curr_raw)) {
        motor_state_.angle_urad =
            scaleToI32(static_cast<int32_t>(pos_raw), cfg_.pos_scale_urad_per_count);
        motor_state_.velocity_urad_s =
            scaleToI32(static_cast<int32_t>(vel_raw), cfg_.vel_scale_urad_s_per_count);
        motor_state_.current_ma =
            scaleToI32(static_cast<int32_t>(curr_raw), cfg_.curr_scale_ma_per_count);
        motor_state_.timestamp_ms = now_ms;
    }

    if (cfg_.poll_status_flags) {
        uint32_t flags = 0U;
        if (readRegister(tmc6460_reg::kStatusFlags, flags)) {
            status_flags_ = flags;
            if ((flags & cfg_.fault_status_mask) != 0U) {
                motor_state_.error_code = static_cast<uint8_t>(MotorFault::DriverFault);
                state_ = ControlState::Fault;
                if (hw_.set_enable_pin != nullptr) {
                    hw_.set_enable_pin(ctx_, false);
                }
            }
        }
    }
}

/*! \brief 拉高使能脚并进入 Enabled 状态（Fault 态拒绝） */
SendResult Tmc6460MotorDriver::enable() noexcept {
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

/*! \brief 切入停机模式并拉低使能脚（滑行卸力） */
SendResult Tmc6460MotorDriver::disable() noexcept {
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

/*! \brief 清零目标速度、切入停机模式并进入 Stop 锁存态 */
SendResult Tmc6460MotorDriver::stop() noexcept {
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

/*! \brief 清除通信错误、状态标志与 Fault 锁存，恢复至 Standby 态 */
SendResult Tmc6460MotorDriver::clearFault() noexcept {
    if (!initialized_) {
        return SendResult::NotReady;
    }
    comm_err_cnt_ = 0U;
    status_flags_ = 0U;
    motor_state_.error_code = 0U;
    state_ = ControlState::Standby;
    return SendResult::Queued;
}

/*! \brief 下发位置/速度/电流闭环指令（经限幅与标度逆换算写入芯片寄存器） */
SendResult Tmc6460MotorDriver::submit(const Command &cmd) noexcept {
    if (!initialized_) {
        return SendResult::NotReady;
    }
    if (state_ == ControlState::Fault || state_ == ControlState::Stop) {
        return SendResult::Blocked;
    }
    if (state_ == ControlState::Standby) {
        return SendResult::NotReady;
    }
    if (cmd.deadline_ms != 0U &&
        plat::base::isTimeDue(motor_state_.timestamp_ms, cmd.deadline_ms)) {
        return SendResult::Expired;
    }

    bool ok = false;
    switch (cmd.mode) {
        case ControlMode::Position: {
            const int32_t raw_pos = unscaleToI32(cmd.position_urad, cfg_.pos_scale_urad_per_count);
            ok = writeRegister(tmc6460_reg::kMccMotionMode, kModePosition) &&
                 writeRegister(tmc6460_reg::kFocTargetPos, static_cast<uint32_t>(raw_pos));
            break;
        }
        case ControlMode::Velocity: {
            const int32_t clamped_vel = clampI32(cmd.velocity_urad_s, cfg_.max_velocity_urad_s);
            const int32_t raw_vel = unscaleToI32(clamped_vel, cfg_.vel_scale_urad_s_per_count);
            ok = writeRegister(tmc6460_reg::kMccMotionMode, kModeVelocity) &&
                 writeRegister(tmc6460_reg::kFocTargetVel, static_cast<uint32_t>(raw_vel));
            break;
        }
        case ControlMode::Current: {
            const int32_t clamped_ma = clampI32(cmd.current_ma, cfg_.max_current_ma);
            const int32_t raw_curr = unscaleToI32(clamped_ma, cfg_.curr_scale_ma_per_count);
            ok = writeRegister(tmc6460_reg::kMccMotionMode, kModeTorque) &&
                 writeRegister(tmc6460_reg::kFocTargetCurr, static_cast<uint32_t>(raw_curr));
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

/*! \brief 读取最近一次 poll() 刷新的电机物理状态快照 */
bool Tmc6460MotorDriver::readState(MotorState &out) const noexcept {
    if (!initialized_) {
        return false;
    }
    out = motor_state_;
    return true;
}

}  // namespace sdk::motor
