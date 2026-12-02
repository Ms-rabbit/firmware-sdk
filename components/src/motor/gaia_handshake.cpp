/*!
    \file       gaia_handshake.cpp
    \brief      Gaia 使能/失能安全协商、上电防残留 STOP 守卫与可选限幅回滚实现（零台架硬编码）
*/
#include "sdk/motor/detail/gaia_handshake.hpp"
#include "plat/base/time_wrap.hpp"

namespace sdk::motor::detail {

namespace {

constexpr uint32_t kHandshakeTimeoutMs   = 6000U;
constexpr uint32_t kPhaseTimeoutMs       = 2000U;
constexpr uint8_t  kEnabledFaultDebounce = 3U;
constexpr uint8_t  kDrvFsmIdle           = 0U;
constexpr uint8_t  kDrvFsmRun            = 7U;
constexpr uint8_t  kDrvFsmFault          = 9U;
constexpr uint8_t  kDrvErrorMask         = 0x0FU;

constexpr uint16_t toGaiaWireMode(ControlMode mode) noexcept
{
    switch (mode)
    {
        case ControlMode::Position: return gaia_protocol::kModePosition;
        case ControlMode::Velocity: return gaia_protocol::kModeVelocity;
        case ControlMode::Current:  return gaia_protocol::kModeCurrent;
        default:                    return gaia_protocol::kModePosition;
    }
}

} // namespace

GaiaHandshake::GaiaHandshake(GaiaLink& link, GaiaDevice& dev) noexcept
    : link_(link), dev_(dev)
{
}

void GaiaHandshake::reset() noexcept
{
    step_                 = Step::Idle;
    phase_                = Phase::None;
    control_state_        = ControlState::Standby;
    disable_target_state_ = ControlState::Standby;
    reply_count_          = 0U;
    command_time_         = 0U;
    deadline_             = 0U;
    phase_deadline_       = 0U;
    original_current_q15_ = 0U;
    original_speed_q15_   = 0U;
    touched_              = 0U;
    unhealthy_count_      = 0U;
    stop_submitted_       = false;
    boot_stop_pending_    = false;
    disabled_confirmed_   = false;
    restore_failed_       = false;
}

void GaiaHandshake::clearFault() noexcept
{
    step_                 = Step::Idle;
    phase_                = Phase::None;
    control_state_        = ControlState::Standby;
    disable_target_state_ = ControlState::Standby;
    unhealthy_count_      = 0U;
    stop_submitted_       = false;
    boot_stop_pending_    = false;
    if (touched_ == 0U)
    {
        restore_failed_ = false;
    }
}

void GaiaHandshake::requestBootStop(uint32_t now_ms) noexcept
{
    boot_stop_pending_  = true;
    disabled_confirmed_ = false;
    command_time_       = now_ms;
    stop_submitted_     = (link_.sendStop() == SendResult::Queued);
}

void GaiaHandshake::forceStop(uint32_t now_ms, bool stop_submitted) noexcept
{
    step_                 = Step::Idle;
    phase_                = Phase::None;
    control_state_        = ControlState::Stop;
    disable_target_state_ = ControlState::Stop;
    unhealthy_count_      = 0U;
    boot_stop_pending_    = false;
    disabled_confirmed_   = false;
    command_time_         = now_ms;
    phase_deadline_       = now_ms + kPhaseTimeoutMs;
    stop_submitted_       = stop_submitted;
}

void GaiaHandshake::forceFault(uint32_t now_ms) noexcept
{
    fail(now_ms);
}

bool GaiaHandshake::hasFreshIdleAfterStop() const noexcept
{
    const MotorState& st = dev_.state();
    return (dev_.info().info1_count > 0U) &&
           st.online &&
           ((st.error_code & kDrvErrorMask) == 0U) &&
           (dev_.moduleFsm() == kDrvFsmIdle) &&
           link_.stopDelivered() &&
           (static_cast<int32_t>(link_.stopWireMs() - command_time_) >= 0) &&
           (static_cast<int32_t>(dev_.info().info1_ms - link_.stopWireMs()) > 0);
}

SendResult GaiaHandshake::startEnable(uint32_t now_ms, const GaiaEnableConfig& cfg) noexcept
{
    if (boot_stop_pending_ ||
        (control_state_ == ControlState::Stop) ||
        (control_state_ == ControlState::Fault) ||
        (touched_ != 0U) ||
        restore_failed_ ||
        link_.isBlocked())
    {
        return SendResult::Blocked;
    }
    if (step_ != Step::Idle)
    {
        return SendResult::Busy;
    }
    if (control_state_ == ControlState::Enabled)
    {
        return SendResult::Overwritten;
    }

    const uint32_t   cnt = dev_.info().info4_count;
    const SendResult r   = link_.sendConfigRead(gaia_protocol::kRegInfo4);
    if (r != SendResult::Queued)
    {
        return r;
    }

    if (++generation_ == 0U)
    {
        ++generation_;
    }

    active_mode_        = cfg.mode;
    current_limit_q15_  = cfg.current_limit_q15;
    speed_limit_q15_    = cfg.speed_limit_q15;
    disabled_confirmed_ = false;

    const uint32_t total_timeout = (cfg.timeout_ms > 0U) ? cfg.timeout_ms : kHandshakeTimeoutMs;

    step_            = Step::Enabling;
    phase_           = Phase::Base4;
    control_state_   = ControlState::Calibrating;
    reply_count_     = cnt;
    touched_         = 0U;
    unhealthy_count_ = 0U;
    deadline_        = now_ms + total_timeout;
    phase_deadline_  = now_ms + kPhaseTimeoutMs;
    return SendResult::Queued;
}

SendResult GaiaHandshake::startDisable(uint32_t now_ms) noexcept
{
    if (step_ == Step::Disabling)
    {
        return SendResult::Busy;
    }

    if ((control_state_ == ControlState::Stop) || (control_state_ == ControlState::Fault))
    {
        disable_target_state_ = control_state_;
    }
    else
    {
        disable_target_state_ = ControlState::Standby;
        control_state_        = ControlState::Calibrating;
    }

    boot_stop_pending_  = false;
    disabled_confirmed_ = false;
    step_               = Step::Disabling;
    phase_              = Phase::WaitIdle;
    unhealthy_count_    = 0U;
    command_time_       = now_ms;
    stop_submitted_     = (link_.sendStop() == SendResult::Queued);
    deadline_           = now_ms + kHandshakeTimeoutMs;
    phase_deadline_     = now_ms + kPhaseTimeoutMs;
    return SendResult::Queued;
}

void GaiaHandshake::tick(uint32_t now_ms) noexcept
{
    /* 1. 上电非锁存 STOP 守卫：无电机时保持 Standby 不报障，收到 post-STOP IDLE 后解除阻塞 */
    if (boot_stop_pending_ && (control_state_ == ControlState::Standby) && (step_ == Step::Idle))
    {
        if (!stop_submitted_)
        {
            if (link_.sendStop() == SendResult::Queued)
            {
                stop_submitted_ = true;
                command_time_   = now_ms;
            }
            return;
        }
        if ((dev_.info().info1_count > 0U) && dev_.state().online)
        {
            if (((dev_.state().error_code & kDrvErrorMask) != 0U) || (dev_.moduleFsm() != kDrvFsmIdle))
            {
                fail(now_ms);
                return;
            }
            if (hasFreshIdleAfterStop())
            {
                boot_stop_pending_  = false;
                disabled_confirmed_ = true;
                link_.clearBlock();
            }
        }
        return;
    }

    if (link_.isBlocked() && (step_ == Step::Idle) &&
        (control_state_ != ControlState::Stop) && (control_state_ != ControlState::Fault))
    {
        fail(now_ms);
        return;
    }

    if (step_ == Step::Enabling)
    {
        advanceEnable(now_ms);
        return;
    }
    if (step_ == Step::Disabling)
    {
        advanceDisable(now_ms);
        return;
    }

    /* 2. Stop / Fault 态持续确认物理 STOP 到位并在需要时自动回滚改写过的限幅寄存器 */
    if ((control_state_ == ControlState::Stop) || (control_state_ == ControlState::Fault))
    {
        advanceStoppedRollback(now_ms);
        return;
    }

    /* 3. Enabled 态连续 3 拍防抖监测驱动在线、无故障且 FSM == RUN */
    if (control_state_ == ControlState::Enabled)
    {
        const MotorState& st      = dev_.state();
        const bool        healthy = st.online &&
                                    ((st.error_code & kDrvErrorMask) == 0U) &&
                                    (dev_.moduleFsm() == kDrvFsmRun);
        if (healthy)
        {
            unhealthy_count_ = 0U;
        }
        else
        {
            if (unhealthy_count_ < kEnabledFaultDebounce)
            {
                unhealthy_count_++;
            }
            if (unhealthy_count_ >= kEnabledFaultDebounce)
            {
                fail(now_ms);
            }
        }
    }
}

void GaiaHandshake::advanceEnable(uint32_t now_ms) noexcept
{
    if (plat::base::isTimeDue(now_ms, deadline_) || plat::base::isTimeDue(now_ms, phase_deadline_))
    {
        fail(now_ms);
        return;
    }

    if (((dev_.state().error_code & kDrvErrorMask) != 0U) || (dev_.moduleFsm() == kDrvFsmFault))
    {
        fail(now_ms);
        return;
    }

    switch (phase_)
    {
        case Phase::Base4:
            if (dev_.info().info4_count != reply_count_)
            {
                const GaiaInfo4& i4 = dev_.info().info4;
                if ((current_limit_q15_ != 0U) &&
                    ((i4.max_current_q15 < current_limit_q15_) || (i4.protect_limit_q15 > current_limit_q15_)))
                {
                    fail(now_ms);
                    return;
                }
                original_current_q15_ = i4.max_current_q15;
                const uint32_t cnt    = dev_.info().info6_count;
                if (link_.sendConfigRead(gaia_protocol::kRegInfo6) == SendResult::Queued)
                {
                    reply_count_    = cnt;
                    phase_          = Phase::Base6;
                    phase_deadline_ = now_ms + kPhaseTimeoutMs;
                }
            }
            break;

        case Phase::Base6:
            if (dev_.info().info6_count != reply_count_)
            {
                const GaiaInfo6& i6 = dev_.info().info6;
                if (i6.spd_limit_q15 == 0U)
                {
                    fail(now_ms);
                    return;
                }
                original_speed_q15_ = i6.spd_limit_q15;
                if (link_.sendConfigWrite16(gaia_protocol::kRegMode, toGaiaWireMode(active_mode_)) ==
                    SendResult::Queued)
                {
                    if (current_limit_q15_ != 0U)
                    {
                        phase_ = Phase::SetCurrent;
                    }
                    else if (speed_limit_q15_ != 0U)
                    {
                        phase_ = Phase::SetSpeed;
                    }
                    else
                    {
                        phase_ = Phase::Arm;
                    }
                    phase_deadline_ = now_ms + kPhaseTimeoutMs;
                }
            }
            break;

        case Phase::SetCurrent:
            if (link_.sendConfigWrite16(gaia_protocol::kRegMaxCur, current_limit_q15_) == SendResult::Queued)
            {
                touched_ |= 0x01U;
                phase_          = Phase::QueryCurrent;
                phase_deadline_ = now_ms + kPhaseTimeoutMs;
            }
            break;

        case Phase::QueryCurrent:
        {
            const uint32_t cnt = dev_.info().info4_count;
            if (link_.sendConfigRead(gaia_protocol::kRegInfo4) == SendResult::Queued)
            {
                reply_count_    = cnt;
                phase_          = Phase::CheckCurrent;
                phase_deadline_ = now_ms + kPhaseTimeoutMs;
            }
            break;
        }

        case Phase::CheckCurrent:
            if (dev_.info().info4_count != reply_count_)
            {
                if (dev_.info().info4.max_current_q15 != current_limit_q15_)
                {
                    fail(now_ms);
                    return;
                }
                phase_          = (speed_limit_q15_ != 0U) ? Phase::SetSpeed : Phase::Arm;
                phase_deadline_ = now_ms + kPhaseTimeoutMs;
            }
            break;

        case Phase::SetSpeed:
            if (link_.sendConfigWrite16(gaia_protocol::kRegSpdLimit, speed_limit_q15_) == SendResult::Queued)
            {
                touched_ |= 0x02U;
                phase_          = Phase::QuerySpeed;
                phase_deadline_ = now_ms + kPhaseTimeoutMs;
            }
            break;

        case Phase::QuerySpeed:
        {
            const uint32_t cnt = dev_.info().info6_count;
            if (link_.sendConfigRead(gaia_protocol::kRegInfo6) == SendResult::Queued)
            {
                reply_count_    = cnt;
                phase_          = Phase::CheckSpeed;
                phase_deadline_ = now_ms + kPhaseTimeoutMs;
            }
            break;
        }

        case Phase::CheckSpeed:
            if (dev_.info().info6_count != reply_count_)
            {
                if (dev_.info().info6.spd_limit_q15 != speed_limit_q15_)
                {
                    fail(now_ms);
                    return;
                }
                phase_          = Phase::Arm;
                phase_deadline_ = now_ms + kPhaseTimeoutMs;
            }
            break;

        case Phase::Arm:
        {
            const SendResult r = link_.enableTargetTx(generation_);
            if (r == SendResult::Queued)
            {
                phase_          = Phase::SendEnable;
                phase_deadline_ = now_ms + kPhaseTimeoutMs;
            }
            else if (r == SendResult::Blocked)
            {
                fail(now_ms);
            }
            break;
        }

        case Phase::SendEnable:
            if (link_.sendEnable() == SendResult::Queued)
            {
                command_time_   = now_ms;
                phase_          = Phase::WaitRunning;
                phase_deadline_ = deadline_;
            }
            break;

        case Phase::WaitRunning:
            if ((dev_.info().info1_count > 0U) &&
                (dev_.moduleFsm() == kDrvFsmRun) &&
                link_.enableDelivered() &&
                (static_cast<int32_t>(link_.enableWireMs() - command_time_) >= 0) &&
                (static_cast<int32_t>(dev_.info().info1_ms - link_.enableWireMs()) > 0))
            {
                control_state_   = ControlState::Enabled;
                step_            = Step::Idle;
                phase_           = Phase::None;
                unhealthy_count_ = 0U;
            }
            break;

        default:
            fail(now_ms);
            break;
    }
}

void GaiaHandshake::advanceDisable(uint32_t now_ms) noexcept
{
    if (plat::base::isTimeDue(now_ms, deadline_) || plat::base::isTimeDue(now_ms, phase_deadline_))
    {
        if (touched_ != 0U)
        {
            restore_failed_ = true;
        }
        fail(now_ms);
        return;
    }

    switch (phase_)
    {
        case Phase::WaitIdle:
            if (!stop_submitted_)
            {
                if (link_.sendStop() == SendResult::Queued)
                {
                    stop_submitted_ = true;
                    command_time_   = now_ms;
                    phase_deadline_ = now_ms + kPhaseTimeoutMs;
                }
                break;
            }
            if (hasFreshIdleAfterStop())
            {
                disabled_confirmed_ = true;
                if (touched_ == 0U)
                {
                    if (disable_target_state_ == ControlState::Standby)
                    {
                        link_.clearBlock();
                    }
                    control_state_ = disable_target_state_;
                    step_          = Step::Idle;
                    phase_         = Phase::None;
                }
                else if ((touched_ & 0x01U) != 0U)
                {
                    phase_          = Phase::RestoreCurrent;
                    phase_deadline_ = now_ms + kPhaseTimeoutMs;
                }
                else
                {
                    phase_          = Phase::RestoreSpeed;
                    phase_deadline_ = now_ms + kPhaseTimeoutMs;
                }
            }
            break;

        case Phase::RestoreCurrent:
            if ((touched_ & 0x01U) == 0U)
            {
                phase_          = Phase::RestoreSpeed;
                phase_deadline_ = now_ms + kPhaseTimeoutMs;
                break;
            }
            if (link_.sendConfigWrite16(gaia_protocol::kRegMaxCur, original_current_q15_) == SendResult::Queued)
            {
                phase_          = Phase::RestoreQuery4;
                phase_deadline_ = now_ms + kPhaseTimeoutMs;
            }
            break;

        case Phase::RestoreQuery4:
        {
            const uint32_t cnt = dev_.info().info4_count;
            if (link_.sendConfigRead(gaia_protocol::kRegInfo4) == SendResult::Queued)
            {
                reply_count_    = cnt;
                phase_          = Phase::RestoreCheck4;
                phase_deadline_ = now_ms + kPhaseTimeoutMs;
            }
            break;
        }

        case Phase::RestoreCheck4:
            if (dev_.info().info4_count != reply_count_)
            {
                if (dev_.info().info4.max_current_q15 != original_current_q15_)
                {
                    restore_failed_ = true;
                    fail(now_ms);
                    return;
                }
                touched_ = static_cast<uint8_t>(touched_ & ~0x01U);
                if ((touched_ & 0x02U) == 0U)
                {
                    if (disable_target_state_ == ControlState::Standby)
                    {
                        link_.clearBlock();
                    }
                    control_state_ = disable_target_state_;
                    step_          = Step::Idle;
                    phase_         = Phase::None;
                }
                else
                {
                    phase_          = Phase::RestoreSpeed;
                    phase_deadline_ = now_ms + kPhaseTimeoutMs;
                }
            }
            break;

        case Phase::RestoreSpeed:
            if ((touched_ & 0x02U) == 0U)
            {
                if (disable_target_state_ == ControlState::Standby)
                {
                    link_.clearBlock();
                }
                control_state_ = disable_target_state_;
                step_          = Step::Idle;
                phase_         = Phase::None;
                break;
            }
            if (link_.sendConfigWrite16(gaia_protocol::kRegSpdLimit, original_speed_q15_) == SendResult::Queued)
            {
                phase_          = Phase::RestoreQuery6;
                phase_deadline_ = now_ms + kPhaseTimeoutMs;
            }
            break;

        case Phase::RestoreQuery6:
        {
            const uint32_t cnt = dev_.info().info6_count;
            if (link_.sendConfigRead(gaia_protocol::kRegInfo6) == SendResult::Queued)
            {
                reply_count_    = cnt;
                phase_          = Phase::RestoreCheck6;
                phase_deadline_ = now_ms + kPhaseTimeoutMs;
            }
            break;
        }

        case Phase::RestoreCheck6:
            if (dev_.info().info6_count != reply_count_)
            {
                if (dev_.info().info6.spd_limit_q15 != original_speed_q15_)
                {
                    restore_failed_ = true;
                    fail(now_ms);
                    return;
                }
                touched_ = static_cast<uint8_t>(touched_ & ~0x02U);
                if (disable_target_state_ == ControlState::Standby)
                {
                    link_.clearBlock();
                }
                control_state_ = disable_target_state_;
                step_          = Step::Idle;
                phase_         = Phase::None;
            }
            break;

        default:
            fail(now_ms);
            break;
    }
}

void GaiaHandshake::advanceStoppedRollback(uint32_t now_ms) noexcept
{
    if (!stop_submitted_)
    {
        if (link_.sendStop() == SendResult::Queued)
        {
            stop_submitted_ = true;
            command_time_   = now_ms;
            phase_deadline_ = now_ms + kPhaseTimeoutMs;
        }
        return;
    }

    if (!disabled_confirmed_)
    {
        if (!hasFreshIdleAfterStop())
        {
            return;
        }
        disabled_confirmed_ = true;
        if ((touched_ != 0U) && !restore_failed_)
        {
            disable_target_state_ = control_state_;
            step_                 = Step::Disabling;
            phase_                = ((touched_ & 0x01U) != 0U) ? Phase::RestoreCurrent : Phase::RestoreSpeed;
            deadline_             = now_ms + kHandshakeTimeoutMs;
            phase_deadline_       = now_ms + kPhaseTimeoutMs;
        }
    }
}

void GaiaHandshake::fail(uint32_t now_ms) noexcept
{
    const bool stop_ok    = (link_.sendStop() == SendResult::Queued);
    control_state_        = (control_state_ == ControlState::Stop) ? ControlState::Stop : ControlState::Fault;
    disable_target_state_ = control_state_;
    step_                 = Step::Idle;
    phase_                = Phase::None;
    unhealthy_count_      = 0U;
    boot_stop_pending_    = false;
    disabled_confirmed_   = false;
    command_time_         = now_ms;
    phase_deadline_       = now_ms + kPhaseTimeoutMs;
    stop_submitted_       = stop_ok;
}

} // namespace sdk::motor::detail
