/*!
    \file       gaia_motor_driver.cpp
    \brief      Gaia 电机驱动门面实现（复用 plat::sync::CriticalGuard 与 GaiaLink::sendTarget）
*/
#include "sdk/motor/gaia_motor_driver.hpp"
#include "plat/sync/critical_guard.hpp"

namespace sdk::motor {

GaiaMotorDriver::GaiaMotorDriver(UartBus_t&   bus,
                                 DelayStartFn start_delay,
                                 void*        delay_ctx,
                                 uint8_t      dev_id) noexcept
    : link_(bus, start_delay, delay_ctx, dev_id),
      dev_(),
      handshake_(link_, dev_)
{
}

InitResult GaiaMotorDriver::init() noexcept
{
    if (!link_.init())
    {
        return InitResult::BusInitFailed;
    }
    dev_.reset();
    handshake_.reset();
    now_ms_      = 0U;
    initialized_ = true;
    return InitResult::Success;
}

void GaiaMotorDriver::poll(uint32_t now_ms) noexcept
{
    if (!initialized_)
    {
        return;
    }
    now_ms_ = now_ms;
    link_.poll(now_ms, dev_);
    {
        plat::sync::CriticalGuard g;
        dev_.checkWatchdog(now_ms, watchdog_ms_);
    }
    handshake_.tick(now_ms);
}

SendResult GaiaMotorDriver::submit(const Command& cmd) noexcept
{
    if (!initialized_)
    {
        return SendResult::NotReady;
    }
    if (link_.isBlocked() ||
        (handshake_.state() == ControlState::Stop) ||
        (handshake_.state() == ControlState::Fault))
    {
        return SendResult::Blocked;
    }
    if (handshake_.isBusy())
    {
        return SendResult::Busy;
    }
    if (!handshake_.isEnabled())
    {
        return SendResult::NotReady;
    }
    if (cmd.mode != handshake_.activeMode())
    {
        return SendResult::ParamError;
    }

    return link_.sendTarget(cmd);
}

SendResult GaiaMotorDriver::enable() noexcept
{
    return initialized_ ? handshake_.startEnable(now_ms_, cfg_) : SendResult::NotReady;
}

SendResult GaiaMotorDriver::disable() noexcept
{
    return initialized_ ? handshake_.startDisable(now_ms_) : SendResult::NotReady;
}

SendResult GaiaMotorDriver::stop() noexcept
{
    if (!initialized_)
    {
        return SendResult::NotReady;
    }
    const SendResult r = link_.sendStop();
    handshake_.forceStop(now_ms_, r == SendResult::Queued);
    return r;
}

void GaiaMotorDriver::requestBootStop() noexcept
{
    if (initialized_)
    {
        handshake_.requestBootStop(now_ms_);
    }
}

void GaiaMotorDriver::fault() noexcept
{
    if (initialized_)
    {
        handshake_.forceFault(now_ms_);
    }
}

SendResult GaiaMotorDriver::clearFault() noexcept
{
    if (!initialized_)
    {
        return SendResult::NotReady;
    }
    if (handshake_.isBusy() || handshake_.hasTouchedLimits() || handshake_.isRestoreFailed())
    {
        return SendResult::Busy;
    }
    link_.clearBlock();
    handshake_.clearFault();
    return SendResult::Queued;
}

bool GaiaMotorDriver::readState(MotorState& out) const noexcept
{
    if (!initialized_)
    {
        return false;
    }
    plat::sync::CriticalGuard g;
    out = dev_.state();
    return true;
}

ControlState GaiaMotorDriver::controlState() const noexcept
{
    return handshake_.state();
}

bool GaiaMotorDriver::isOnline() const noexcept
{
    if (!initialized_)
    {
        return false;
    }
    plat::sync::CriticalGuard g;
    return dev_.online();
}

bool GaiaMotorDriver::getInfo(GaiaInfo& out) const noexcept
{
    if (!initialized_)
    {
        return false;
    }
    plat::sync::CriticalGuard g;
    out = dev_.info();
    return true;
}

SendResult GaiaMotorDriver::readRegister(uint8_t index) noexcept
{
    return initialized_ ? link_.sendConfigRead(index) : SendResult::NotReady;
}

SendResult GaiaMotorDriver::writeRegister(uint8_t index, uint16_t value) noexcept
{
    return initialized_ ? link_.sendConfigWrite16(index, value) : SendResult::NotReady;
}

bool GaiaMotorDriver::getLastRead(uint8_t& index, uint32_t& value) const noexcept
{
    if (!initialized_)
    {
        return false;
    }
    plat::sync::CriticalGuard g;
    return dev_.lastRead(index, value);
}

void GaiaMotorDriver::handleDelayTimerElapsed() noexcept
{
    if (initialized_)
    {
        link_.onDelayTimerElapsed();
    }
}

} // namespace sdk::motor
