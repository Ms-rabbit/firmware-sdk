/*!
    \file       gaia_handshake.hpp
    \brief      Gaia 使能/失能安全协商与可选限幅寄存器回滚状态机（零台架硬编码）
*/
#pragma once

#include "sdk/motor/detail/gaia_device.hpp"
#include "sdk/motor/detail/gaia_link.hpp"
#include "sdk/motor/motor_types.hpp"
#include <cstdint>

namespace sdk::motor {

/*!
    \brief Gaia 使能策略配置（零台架业务硬编码，限幅改写与回滚均按需可选）
    \details current_limit_q15 / speed_limit_q15 为 0 时跳过对应寄存器改写与回滚；
             非 0 时在使能前校验并临时写入，失能停机后自动回滚为电机原值。
*/
struct GaiaEnableConfig {
    ControlMode mode{ControlMode::Position}; /*!< 目标闭环控制模式 */
    uint16_t    current_limit_q15{0U};       /*!< 可选安全电流上限 (Q15, 0=不改写) */
    uint16_t    speed_limit_q15{0U};         /*!< 可选安全速度上限 (Q15, 0=不改写) */
    uint32_t    timeout_ms{6000U};           /*!< 使能握手总超时 (ms, 0=采用默认 6000ms) */
};

namespace detail {

class GaiaHandshake final {
public:
    GaiaHandshake(GaiaLink& link, GaiaDevice& dev) noexcept;

    void       reset() noexcept;
    void       clearFault() noexcept;
    void       requestBootStop(uint32_t now_ms) noexcept;
    void       forceStop(uint32_t now_ms, bool stop_submitted) noexcept;
    void       forceFault(uint32_t now_ms) noexcept;
    SendResult startEnable(uint32_t now_ms, const GaiaEnableConfig& cfg) noexcept;
    SendResult startDisable(uint32_t now_ms) noexcept;
    void       tick(uint32_t now_ms) noexcept;

    bool         isBusy() const noexcept              { return step_ != Step::Idle; }
    bool         isEnabled() const noexcept           { return control_state_ == ControlState::Enabled; }
    bool         isBootStopPending() const noexcept   { return boot_stop_pending_; }
    bool         isDisabledConfirmed() const noexcept { return disabled_confirmed_; }
    bool         hasTouchedLimits() const noexcept    { return touched_ != 0U; }
    bool         isRestoreFailed() const noexcept     { return restore_failed_; }
    bool         isDisableWaiting() const noexcept    { return step_ == Step::Disabling; }
    ControlMode  activeMode() const noexcept          { return active_mode_; }
    ControlState state() const noexcept               { return control_state_; }

private:
    enum class Step : uint8_t { Idle = 0U, Enabling, Disabling };
    enum class Phase : uint8_t {
        None = 0U,
        Base4 = 1U, Base6, SetCurrent, QueryCurrent, CheckCurrent,
        SetSpeed, QuerySpeed, CheckSpeed, Arm, SendEnable, WaitRunning,
        WaitIdle = 19U,
        RestoreCurrent = 20U, RestoreQuery4, RestoreCheck4,
        RestoreSpeed, RestoreQuery6, RestoreCheck6,
    };

    bool hasFreshIdleAfterStop() const noexcept;
    void advanceEnable(uint32_t now_ms) noexcept;
    void advanceDisable(uint32_t now_ms) noexcept;
    void advanceStoppedRollback(uint32_t now_ms) noexcept;
    void fail(uint32_t now_ms) noexcept;

    GaiaLink&   link_;
    GaiaDevice& dev_;

    Step         step_{Step::Idle};
    Phase        phase_{Phase::None};
    ControlState control_state_{ControlState::Standby};
    ControlState disable_target_state_{ControlState::Standby};
    ControlMode  active_mode_{ControlMode::Position};
    uint32_t     generation_{0U};
    uint32_t     reply_count_{0U};
    uint32_t     command_time_{0U};
    uint32_t     deadline_{0U};
    uint32_t     phase_deadline_{0U};
    uint16_t     original_current_q15_{0U};
    uint16_t     original_speed_q15_{0U};
    uint16_t     current_limit_q15_{0U};
    uint16_t     speed_limit_q15_{0U};
    uint8_t      touched_{0U};
    uint8_t      unhealthy_count_{0U};
    bool         stop_submitted_{false};
    bool         boot_stop_pending_{false};
    bool         disabled_confirmed_{false};
    bool         restore_failed_{false};
};

} // namespace detail
} // namespace sdk::motor
