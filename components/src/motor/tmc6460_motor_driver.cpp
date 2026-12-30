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

constexpr uint32_t kMotionModeMask = 0x00001E00U;
constexpr uint8_t kMotionModeShift = 9U;
constexpr uint32_t kModeStopped = 0U;
constexpr uint32_t kModeTorque = 2U;
constexpr uint32_t kModeVelocity = 3U;
constexpr uint32_t kModePosition = 4U;

constexpr uint32_t kGdrvDrvEnMask = 0x00010000U;
constexpr uint8_t kGdrvDrvEnShift = 16U;
constexpr uint32_t kPwmChopMask = 0x00000007U;
constexpr uint8_t kPwmChopShift = 0U;
constexpr uint32_t kPwmChopCenterAligned = 7U;
constexpr uint32_t kPowerOnWaitMs = 20U;

/*! \brief 将有符号 32 位整数非对称钳位在 [min_val, max_val]（区间非法时返回 0） */
int32_t clampRangeI32(int32_t val, int32_t min_val, int32_t max_val) noexcept {
    if (min_val > max_val) {
        return 0;
    }
    if (val > max_val) {
        return max_val;
    }
    if (val < min_val) {
        return min_val;
    }
    return val;
}

/*! \brief 将芯片寄存器原始计数按标度系数换算为物理量（纯单精度 FPU，带 NaN 与 int32 饱和保护） */
int32_t scaleToI32(int32_t raw_val, float scale) noexcept {
    constexpr float kMaxI32F = 2147483520.0f; /*!< int32 最大可精确表示的单精度浮点上界 */
    constexpr float kMinI32F = -2147483648.0f;
    const float scaled = static_cast<float>(raw_val) * scale;
    if (!std::isfinite(scaled)) {
        return 0;
    }
    if (scaled >= kMaxI32F) {
        return std::numeric_limits<int32_t>::max();
    }
    if (scaled <= kMinI32F) {
        return std::numeric_limits<int32_t>::min();
    }
    return static_cast<int32_t>(std::lroundf(scaled));
}

/*! \brief 将物理量指令按标度系数逆换算为芯片寄存器计数（纯单精度 FPU，带 NaN 与 int32 饱和保护） */
int32_t unscaleToI32(int32_t phys_val, float scale) noexcept {
    constexpr float kMaxI32F = 2147483520.0f;
    constexpr float kMinI32F = -2147483648.0f;
    const float raw = static_cast<float>(phys_val) / scale;
    if (!std::isfinite(raw)) {
        return 0;
    }
    if (raw >= kMaxI32F) {
        return std::numeric_limits<int32_t>::max();
    }
    if (raw <= kMinI32F) {
        return std::numeric_limits<int32_t>::min();
    }
    return static_cast<int32_t>(std::lroundf(raw));
}

/*! \brief 校验标度系数是否为有限正数 */
bool isValidScale(float scale) noexcept {
    return std::isfinite(scale) && (scale > 0.0f);
}

}  // namespace

/*! \brief 执行 TMC6460 两帧流水线 SPI 读寄存器事务（第 1 帧发地址，第 2 帧移出 32-bit 数据） */
bool Tmc6460MotorDriver::readRegister(uint16_t addr, uint32_t &out_val) noexcept {
    if (!Tmc6460Hw_IsValid(&hw_)) {
        return false;
    }

    const uint8_t addr_hi = static_cast<uint8_t>((addr >> 8U) & 0x03U);
    const uint8_t addr_lo = static_cast<uint8_t>(addr & 0xFFU);

    /* 第 1 帧：下发读请求地址（返回的是上一笔事务的数据，丢弃） */
    uint8_t frame1[6] = {addr_hi, addr_lo, 0U, 0U, 0U, 0U};
    if (!hw_.spi_transfer(ctx_, frame1, sizeof(frame1))) {
        recordCommResult(false);
        return false;
    }

    /* 第 2 帧：移出目标寄存器 32-bit 大端数据（暂去掉 echoed_addr 拦截，避免切 CPOL 首帧误判离线） */
    uint8_t frame2[6] = {addr_hi, addr_lo, 0U, 0U, 0U, 0U};
    const bool ok = hw_.spi_transfer(ctx_, frame2, sizeof(frame2));
    recordCommResult(ok);
    if (!ok) {
        return false;
    }

    out_val = (static_cast<uint32_t>(frame2[2]) << 24U) |
              (static_cast<uint32_t>(frame2[3]) << 16U) | (static_cast<uint32_t>(frame2[4]) << 8U) |
              static_cast<uint32_t>(frame2[5]);
    return true;
}

/*! \brief 执行 6 字节 TMC6460 SPI 写寄存器事务 */
bool Tmc6460MotorDriver::writeRegister(uint16_t addr, uint32_t value) noexcept {
    if (!Tmc6460Hw_IsValid(&hw_)) {
        return false;
    }

    uint8_t frame[6] = {
        static_cast<uint8_t>(0x80U | ((addr >> 8U) & 0x03U)),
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

/*! \brief 对 TMC6460 寄存器指定位域执行读-改-写，保留其余位配置 */
bool Tmc6460MotorDriver::writeField(uint16_t addr, uint32_t mask, uint8_t shift,
                                    uint32_t value) noexcept {
    uint32_t cur = 0U;
    if (!readRegister(addr, cur)) {
        return false;
    }
    const uint32_t next = (cur & ~mask) | ((value << shift) & mask);
    return writeRegister(addr, next);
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
            diag_flags_ |= tmc6460_diag::kDriverStateFault;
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
        !isValidScale(cfg_.curr_scale_ma_per_count) ||
        (cfg_.min_current_ma > cfg_.max_current_ma) ||
        (cfg_.min_velocity_urad_s > cfg_.max_velocity_urad_s) ||
        (cfg_.enable_position_limits && (cfg_.min_position_urad > cfg_.max_position_urad))) {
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
    chip_events_ = 0U;
    mcc_status_ = 0U;
    die_temp_degc_ = 25.0f;
    last_diag_poll_ms_ = 0U;
    diag_flags_ = 0U;
    diag_poll_step_ = 0U;
    enable_grace_polls_ = 0U;
    die_temp_valid_ = false;
    diag_polled_once_ = false;
    state_ = ControlState::Standby;
    motor_state_ = MotorState{};

    if (hw_.set_enable_pin != nullptr) {
        hw_.set_enable_pin(ctx_, false);
    }
    if (hw_.delay_ms != nullptr) {
        hw_.delay_ms(ctx_, kPowerOnWaitMs);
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

    /* 执行可选芯片参数初始化寄存器序列（支持整寄存器直写、位域读-改-写与延时） */
    for (std::size_t i = 0U; i < cfg_.init_reg_count; ++i) {
        const Tmc6460RegWrite &entry = cfg_.init_regs[i];
        bool ok = false;
        if (entry.mask == 0xFFFFFFFFU) {
            ok = writeRegister(entry.addr, entry.value);
        } else {
            ok = writeField(entry.addr, entry.mask, 0U, entry.value);
        }
        if (!ok) {
            return InitResult::HardwareFault;
        }
        if (entry.delay_ms > 0U && hw_.delay_ms != nullptr) {
            hw_.delay_ms(ctx_, entry.delay_ms);
        }
    }

    if (!writeField(tmc6460_reg::kMccMotorMotion, kMotionModeMask, kMotionModeShift,
                    kModeStopped)) {
        return InitResult::HardwareFault;
    }

    if (cfg_.poll_thermal_diag) {
        /* 清除上电复位期间产生的瞬态锁存事件，避免使能后误判 */
        (void)writeRegister(tmc6460_reg::kEvents, 0xFFFFFFFFU);
        (void)writeRegister(tmc6460_reg::kMccStatus, 0x01C00000U);
    }

    raw_pos_ = 0;
    raw_vel_ = 0;
    raw_torque_flux_ = 0U;
    active_motion_mode_ = static_cast<uint8_t>(kModeStopped);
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
        raw_pos_ = static_cast<int32_t>(pos_raw);
        raw_vel_ = static_cast<int32_t>(vel_raw);
        raw_torque_flux_ = curr_raw;
        /* FOC_PID_TORQUE_FLUX_ACTUAL (0x0153) 高 16 位为有符号力矩实际电流 Iq */
        const int16_t torque_raw = static_cast<int16_t>((curr_raw >> 16U) & 0xFFFFU);
        motor_state_.angle_urad = scaleToI32(raw_pos_, cfg_.pos_scale_urad_per_count);
        motor_state_.velocity_urad_s = scaleToI32(raw_vel_, cfg_.vel_scale_urad_s_per_count);
        motor_state_.current_ma =
            scaleToI32(static_cast<int32_t>(torque_raw), cfg_.curr_scale_ma_per_count);
        motor_state_.timestamp_ms = now_ms;
    }

    if (cfg_.poll_status_flags) {
        uint32_t flags = 0U;
        if (readRegister(tmc6460_reg::kStatusFlags, flags)) {
            status_flags_ = flags;
            if ((flags & tmc6460_flag::kGdrvOnState) != 0U) {
                diag_flags_ |= tmc6460_diag::kGdrvOn;
            } else {
                diag_flags_ &= static_cast<uint8_t>(~tmc6460_diag::kGdrvOn);
            }
            if ((flags & cfg_.fault_status_mask) != 0U) {
                uint8_t fault_diag_bit = 0U;
                if ((flags & tmc6460_flag::kOvertempMask) != 0U) {
                    fault_diag_bit |= tmc6460_diag::kChipHwOvertemp;
                }
                if ((flags & tmc6460_flag::kShortUvMask) != 0U) {
                    fault_diag_bit |= tmc6460_diag::kShortOrUvFault;
                }
                latchDriverFault(fault_diag_bit);
            }
        }
    }

    if (cfg_.poll_thermal_diag) {
        pollThermalDiag(now_ms);
    }
}

void Tmc6460MotorDriver::latchDriverFault(uint8_t diag_bit) noexcept {
    diag_flags_ |= static_cast<uint8_t>(diag_bit | tmc6460_diag::kDriverStateFault);
    motor_state_.error_code = static_cast<uint8_t>(MotorFault::DriverFault);
    if (state_ != ControlState::Fault) {
        state_ = ControlState::Fault;
        (void)writeField(tmc6460_reg::kMccMotorMotion, kMotionModeMask, kMotionModeShift,
                         kModeStopped);
        (void)writeField(tmc6460_reg::kMccGdrv, kGdrvDrvEnMask, kGdrvDrvEnShift, 0U);
        active_motion_mode_ = static_cast<uint8_t>(kModeStopped);
        if (hw_.set_enable_pin != nullptr) {
            hw_.set_enable_pin(ctx_, false);
        }
    }
}

void Tmc6460MotorDriver::pollThermalDiag(uint32_t now_ms) noexcept {
    /* 分时轮询：每次只读 1 个诊断寄存器（4 步轮转），避免在单个 1ms 周期内连续 8 次 SPI 阻塞控制环 */
    const uint32_t period_ms = (cfg_.diag_poll_period_ms == 0U) ? 50U : cfg_.diag_poll_period_ms;
    if (diag_polled_once_ && ((now_ms - last_diag_poll_ms_) < period_ms)) {
        return;
    }
    last_diag_poll_ms_ = now_ms;
    diag_polled_once_ = true;

    const bool is_running = (state_ == ControlState::Running) &&
                            (active_motion_mode_ != static_cast<uint8_t>(kModeStopped));
    const uint8_t step = diag_poll_step_;
    diag_poll_step_ = static_cast<uint8_t>((diag_poll_step_ + 1U) & 0x03U);

    if (step == 0U) {
        /* Step 0: 读取 0x0084 ADC.TEMP_RAW（高 16 位为有符号片内结温 TEMP_INT） */
        uint32_t temp_raw = 0U;
        if (readRegister(tmc6460_reg::kAdcTempRaw, temp_raw)) {
            const int16_t temp_int = static_cast<int16_t>((temp_raw >> 16U) & 0xFFFFU);
            constexpr float kLsbToVolt = 1.25f / 32768.0f;
            constexpr float kVoltOffset = 0.622f;
            constexpr float kDegPerVolt = 1250.0f / 3.0f;
            const float tj =
                (static_cast<float>(temp_int) * kLsbToVolt - kVoltOffset) * kDegPerVolt;
            if (std::isfinite(tj)) {
                die_temp_degc_ = tj;
                die_temp_valid_ = true;
            }
        }
        if (die_temp_valid_) {
            if (die_temp_degc_ >= cfg_.chip_temp_warn_degc) {
                diag_flags_ |= tmc6460_diag::kChipTempWarn;
            } else if (die_temp_degc_ < cfg_.chip_temp_recover_degc) {
                diag_flags_ &= static_cast<uint8_t>(~tmc6460_diag::kChipTempWarn);
            }
            if (die_temp_degc_ >= cfg_.chip_temp_cutoff_degc) {
                latchDriverFault(tmc6460_diag::kChipTempSoftCutoff);
            }
        }
    } else if (step == 1U) {
        /* Step 1: 读取 0x0009 CHIP.STATUS_FLAGS（仅对过温与原 kShortUvMask 锁存断电） */
        uint32_t flags = 0U;
        if (readRegister(tmc6460_reg::kStatusFlags, flags)) {
            status_flags_ = flags;
            if ((flags & tmc6460_flag::kGdrvOnState) != 0U) {
                diag_flags_ |= tmc6460_diag::kGdrvOn;
            } else {
                diag_flags_ &= static_cast<uint8_t>(~tmc6460_diag::kGdrvOn);
            }
            if ((flags & tmc6460_flag::kOvertempMask) != 0U) {
                latchDriverFault(tmc6460_diag::kChipHwOvertemp);
            }
            if (is_running && ((flags & tmc6460_flag::kShortUvMask) != 0U)) {
                latchDriverFault(tmc6460_diag::kShortOrUvFault);
            }
            /* 当软件处于 Running 输出态但实测 GDRV_ON=0 时：
             * - 若开启 detect_unexpected_disable：锁存异常退使能故障；
             * - 否则（默认）：自动重拉 DRV_EN 与 DRV_EN_BIT 恢复功率级，消除“假使能瘫痪” */
            if (is_running && state_ != ControlState::Fault &&
                ((flags & tmc6460_flag::kGdrvOnState) == 0U)) {
                if (enable_grace_polls_ > 0U) {
                    --enable_grace_polls_;
                } else if (cfg_.detect_unexpected_disable) {
                    latchDriverFault(tmc6460_diag::kUnexpectedDisable);
                } else {
                    if (hw_.set_enable_pin != nullptr) {
                        hw_.set_enable_pin(ctx_, true);
                    }
                    (void)writeField(tmc6460_reg::kMccPwm, kPwmChopMask, kPwmChopShift,
                                     kPwmChopCenterAligned);
                    (void)writeField(tmc6460_reg::kMccGdrv, kGdrvDrvEnMask, kGdrvDrvEnShift, 1U);
                    active_motion_mode_ = static_cast<uint8_t>(kModeStopped);
                    enable_grace_polls_ = 1U;
                }
            }
        }
    } else if (step == 2U) {
        /* Step 2: 读取 0x000A CHIP.EVENTS（新掩码仅用于 kAnyChipEvent 上报，锁存断电保持原 kShortUvMask） */
        uint32_t events = 0U;
        if (readRegister(tmc6460_reg::kEvents, events)) {
            chip_events_ = events;
            if ((events & tmc6460_flag::kRealChipEventMask) != 0U) {
                diag_flags_ |= tmc6460_diag::kAnyChipEvent;
            } else {
                diag_flags_ &= static_cast<uint8_t>(~tmc6460_diag::kAnyChipEvent);
            }
            if (is_running && ((chip_events_ & tmc6460_flag::kOvertempMask) != 0U)) {
                latchDriverFault(tmc6460_diag::kChipHwOvertemp);
            }
            if (is_running && ((chip_events_ & tmc6460_flag::kShortUvMask) != 0U)) {
                latchDriverFault(tmc6460_diag::kShortOrUvFault);
            }
        }
    } else {
        /* Step 3: 读取 0x0105 MCC_STATUS（单相过温状态/事件掩码） */
        uint32_t mcc_st = 0U;
        if (readRegister(tmc6460_reg::kMccStatus, mcc_st)) {
            mcc_status_ = mcc_st;
        }
    }
}

/*! \brief 先清历史事件、配置中心对齐 PWM、再拉高硬件使能脚并置位 GDRV.DRV_EN_BIT */
SendResult Tmc6460MotorDriver::enable() noexcept {
    if (!initialized_) {
        return SendResult::NotReady;
    }
    if (state_ == ControlState::Fault) {
        return SendResult::Blocked;
    }
    if (state_ == ControlState::Enabled || state_ == ControlState::Running) {
        return SendResult::Queued;
    }
    if (cfg_.poll_thermal_diag) {
        /* 必须在开启功率级前清除历史事件，禁止使能后再清导致开机瞬态故障证据丢失 */
        (void)writeRegister(tmc6460_reg::kEvents, 0xFFFFFFFFU);
        (void)writeRegister(tmc6460_reg::kMccStatus, 0x01C00000U);
        enable_grace_polls_ = 1U;
    }
    if (hw_.set_enable_pin != nullptr) {
        hw_.set_enable_pin(ctx_, true);
    }
    /* 先确保 PWM 中心对齐模式就绪，最后再置位 DRV_EN_BIT 打开功率级 */
    if (!writeField(tmc6460_reg::kMccPwm, kPwmChopMask, kPwmChopShift, kPwmChopCenterAligned) ||
        !writeField(tmc6460_reg::kMccGdrv, kGdrvDrvEnMask, kGdrvDrvEnShift, 1U)) {
        return SendResult::Blocked;
    }
    state_ = ControlState::Enabled;
    return SendResult::Queued;
}

/*! \brief 切入停机模式、关闭 GDRV 使能位并拉低硬件使能脚（滑行卸力） */
SendResult Tmc6460MotorDriver::disable() noexcept {
    if (!initialized_) {
        return SendResult::NotReady;
    }
    (void)writeField(tmc6460_reg::kMccMotorMotion, kMotionModeMask, kMotionModeShift, kModeStopped);
    (void)writeField(tmc6460_reg::kMccGdrv, kGdrvDrvEnMask, kGdrvDrvEnShift, 0U);
    active_motion_mode_ = static_cast<uint8_t>(kModeStopped);
    if (hw_.set_enable_pin != nullptr) {
        hw_.set_enable_pin(ctx_, false);
    }
    if (state_ != ControlState::Fault) {
        state_ = ControlState::Standby;
    }
    return SendResult::Queued;
}

/*! \brief 清零目标速度、切入停机模式、关闭 GDRV 使能位并进入 Stop 锁存态 */
SendResult Tmc6460MotorDriver::stop() noexcept {
    if (!initialized_) {
        return SendResult::NotReady;
    }
    (void)writeRegister(tmc6460_reg::kFocTargetVel, 0U);
    (void)writeField(tmc6460_reg::kMccMotorMotion, kMotionModeMask, kMotionModeShift, kModeStopped);
    (void)writeField(tmc6460_reg::kMccGdrv, kGdrvDrvEnMask, kGdrvDrvEnShift, 0U);
    active_motion_mode_ = static_cast<uint8_t>(kModeStopped);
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
    chip_events_ = 0U;
    if (cfg_.poll_thermal_diag) {
        (void)writeRegister(tmc6460_reg::kEvents, 0xFFFFFFFFU);
        (void)writeRegister(tmc6460_reg::kMccStatus, 0x01C00000U);
        diag_flags_ &= static_cast<uint8_t>(tmc6460_diag::kGdrvOn | tmc6460_diag::kChipTempWarn);
    }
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
            const int32_t target_pos =
                cfg_.enable_position_limits
                    ? clampRangeI32(cmd.position_urad, cfg_.min_position_urad,
                                    cfg_.max_position_urad)
                    : cmd.position_urad;
            const int32_t raw_pos = unscaleToI32(target_pos, cfg_.pos_scale_urad_per_count);
            const bool mode_ok = (active_motion_mode_ == static_cast<uint8_t>(kModePosition)) ||
                                 writeField(tmc6460_reg::kMccMotorMotion, kMotionModeMask,
                                            kMotionModeShift, kModePosition);
            if (mode_ok) {
                active_motion_mode_ = static_cast<uint8_t>(kModePosition);
            }
            ok = mode_ok &&
                 writeRegister(tmc6460_reg::kFocTargetPos, static_cast<uint32_t>(raw_pos));
            break;
        }
        case ControlMode::Velocity: {
            const int32_t clamped_vel = clampRangeI32(cmd.velocity_urad_s, cfg_.min_velocity_urad_s,
                                                      cfg_.max_velocity_urad_s);
            const int32_t raw_vel = unscaleToI32(clamped_vel, cfg_.vel_scale_urad_s_per_count);
            const bool mode_ok = (active_motion_mode_ == static_cast<uint8_t>(kModeVelocity)) ||
                                 writeField(tmc6460_reg::kMccMotorMotion, kMotionModeMask,
                                            kMotionModeShift, kModeVelocity);
            if (mode_ok) {
                active_motion_mode_ = static_cast<uint8_t>(kModeVelocity);
            }
            ok = mode_ok &&
                 writeRegister(tmc6460_reg::kFocTargetVel, static_cast<uint32_t>(raw_vel));
            break;
        }
        case ControlMode::Current: {
            const int32_t clamped_ma =
                clampRangeI32(cmd.current_ma, cfg_.min_current_ma, cfg_.max_current_ma);
            const int32_t raw_curr = clampRangeI32(
                unscaleToI32(clamped_ma, cfg_.curr_scale_ma_per_count), -32768, 32767);
            /* FOC_PID_TORQUE_FLUX_TARGET (0x014E)：高 16 位为 Iq 力矩目标，低 16 位 Id=0 */
            const uint32_t packed =
                static_cast<uint32_t>(static_cast<uint16_t>(static_cast<int16_t>(raw_curr))) << 16U;
            const bool mode_ok = (active_motion_mode_ == static_cast<uint8_t>(kModeTorque)) ||
                                 writeField(tmc6460_reg::kMccMotorMotion, kMotionModeMask,
                                            kMotionModeShift, kModeTorque);
            if (mode_ok) {
                active_motion_mode_ = static_cast<uint8_t>(kModeTorque);
            }
            ok = mode_ok && writeRegister(tmc6460_reg::kFocTargetCurr, packed);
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