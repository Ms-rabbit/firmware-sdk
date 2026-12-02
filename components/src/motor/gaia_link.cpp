/*!
    \file       gaia_link.cpp
    \brief      Gaia 帧传输链路层实现（零额外 chunk 拷贝，组合通用 TxScheduler<20>）
*/
#include "sdk/motor/detail/gaia_link.hpp"
#include "plat/sync/critical_guard.hpp"
#include <cmath>
#include <cstring>

namespace sdk::motor::detail {

GaiaLink::GaiaLink(UartBus_t& bus, DelayStartFn start_delay, void* delay_ctx, uint8_t dev_id) noexcept
    : bus_(bus),
      start_delay_(start_delay),
      delay_ctx_(delay_ctx),
      dev_id_(dev_id)
{
}

bool GaiaLink::init() noexcept
{
    if (!UartBus_IsInitialized(&bus_))
    {
        return false;
    }

    UartBus_RegisterTxCallback(&bus_, &GaiaLink::onTxCompleteStatic, this);
    scheduler_.reset();

    plat::sync::CriticalGuard g;
    rx_accum_len_     = 0U;
    crc_err_count_    = 0U;
    now_ms_           = 0U;
    tx_seq_           = 0U;
    tx_busy_count_    = 0U;
    tx_busy_          = false;
    gap_done_         = true;
    has_pending_      = false;
    pending_len_      = 0U;
    enable_completed_ = 0U;
    enable_wire_ms_   = 0U;
    enable_baseline_  = 0U;
    stop_completed_   = 0U;
    stop_wire_ms_     = 0U;
    stop_baseline_    = 0U;
    in_flight_        = InFlight::None;
    pos_speed_rpm_    = gaia_protocol::kDefaultPosSpeedRpm;
    return true;
}

void GaiaLink::poll(uint32_t now_ms, GaiaDevice& dev) noexcept
{
    now_ms_ = now_ms;

    uint32_t arrival_ms      = 0U;
    uint32_t last_arrival_ms = 0U;

    for (uint8_t iter = 0U; iter < 16U; ++iter)
    {
        const std::size_t space = rx_accum_.size() - rx_accum_len_;
        if (space == 0U)
        {
            break;
        }

        /* 直接读入滑窗尾端，省去中间栈数组与二次 memcpy */
        const std::size_t n = UartBus_ReadStreamTimed(
            &bus_, rx_accum_.data() + rx_accum_len_, &arrival_ms, space);
        if (n == 0U)
        {
            break;
        }
        if (arrival_ms != 0U)
        {
            last_arrival_ms = arrival_ms;
        }
        rx_accum_len_ = static_cast<uint16_t>(rx_accum_len_ + n);

        const uint32_t ts       = (last_arrival_ms != 0U) ? last_arrival_ms : now_ms;
        std::size_t    read_idx = 0U;
        while ((rx_accum_len_ - read_idx) >= gaia_protocol::kFrameLen)
        {
            gaia_protocol::ParseOutput       out{};
            const gaia_protocol::ParseResult pr = gaia_protocol::unpackFeedback(
                rx_accum_.data() + read_idx, rx_accum_len_ - read_idx, out);
            if (pr == gaia_protocol::ParseResult::FrameOk)
            {
                {
                    plat::sync::CriticalGuard g;
                    dev.mergeFrame(out.index, out.payload, ts);
                }
                read_idx += out.consumed;
            }
            else if (pr == gaia_protocol::ParseResult::NoFrameHeader)
            {
                read_idx += 1U;
            }
            else if (pr == gaia_protocol::ParseResult::CrcError)
            {
                read_idx += 1U;
                crc_err_count_++;
            }
            else
            {
                break;
            }
        }

        if (read_idx > 0U)
        {
            const std::size_t remain = rx_accum_len_ - read_idx;
            if (remain > 0U)
            {
                std::memmove(rx_accum_.data(), rx_accum_.data() + read_idx, remain);
            }
            rx_accum_len_ = static_cast<uint16_t>(remain);
        }
    }

    kickNext();
}

void GaiaLink::setPositionSpeedRpm(float rpm) noexcept
{
    if (!std::isfinite(rpm))
    {
        return;
    }
    if (rpm < 0.0f)
    {
        rpm = 0.0f;
    }
    else if (rpm > gaia_protocol::kMaxRpm)
    {
        rpm = gaia_protocol::kMaxRpm;
    }
    pos_speed_rpm_ = rpm;
}

SendResult GaiaLink::sendTarget(const Command& cmd) noexcept
{
    uint8_t frame[gaia_protocol::kFrameLen];
    if (gaia_protocol::packCommandFrame(dev_id_, cmd, frame, pos_speed_rpm_) == 0U)
    {
        return SendResult::ParamError;
    }

    SendResult res = SendResult::ParamError;
    {
        plat::sync::CriticalGuard g;
        uint32_t next_seq = tx_seq_ + 1U;
        if (next_seq == 0U)
        {
            next_seq = 1U;
        }
        res = scheduler_.pushTarget(frame, next_seq, cmd.deadline_ms, now_ms_);
        if ((res == SendResult::Queued) || (res == SendResult::Overwritten))
        {
            tx_seq_ = next_seq;
        }
    }
    kickNext();
    return res;
}

SendResult GaiaLink::sendEnable() noexcept
{
    uint8_t frame[gaia_protocol::kFrameLen];
    if (gaia_protocol::packControlFrame(dev_id_, gaia_protocol::kCmdEnable, 0.0f, 0.0f, 0.0f, frame) == 0U)
    {
        return SendResult::ParamError;
    }

    SendResult res = SendResult::ParamError;
    {
        plat::sync::CriticalGuard g;
        res = scheduler_.pushNormal(frame, false);
        if (res == SendResult::Queued)
        {
            enable_baseline_ = enable_completed_;
        }
    }
    kickNext();
    return res;
}

SendResult GaiaLink::sendStop() noexcept
{
    uint8_t frame[gaia_protocol::kFrameLen];
    if (gaia_protocol::packStopFrame(dev_id_, frame) == 0U)
    {
        return SendResult::ParamError;
    }

    SendResult res = SendResult::ParamError;
    {
        plat::sync::CriticalGuard g;
        has_pending_ = false;
        res          = scheduler_.pushStop(frame);
        if (res == SendResult::Queued)
        {
            stop_baseline_ = stop_completed_;
        }
    }
    kickNext();
    return res;
}

SendResult GaiaLink::enableTargetTx(uint32_t generation) noexcept
{
    plat::sync::CriticalGuard g;
    return scheduler_.enableTargetTx(generation);
}

void GaiaLink::clearBlock() noexcept
{
    plat::sync::CriticalGuard g;
    scheduler_.clearBlock();
}

SendResult GaiaLink::sendConfigRead(uint8_t index) noexcept
{
    uint8_t frame[gaia_protocol::kFrameLen];
    if (gaia_protocol::packConfigRead(dev_id_, index, frame) == 0U)
    {
        return SendResult::ParamError;
    }

    SendResult res = SendResult::ParamError;
    {
        plat::sync::CriticalGuard g;
        res = scheduler_.pushNormal(frame, true);
    }
    kickNext();
    return res;
}

SendResult GaiaLink::sendConfigWrite16(uint8_t index, uint16_t value_q15) noexcept
{
    uint8_t frame[gaia_protocol::kFrameLen];
    if (gaia_protocol::packConfigWrite16(dev_id_, index, value_q15, frame) == 0U)
    {
        return SendResult::ParamError;
    }

    SendResult res = SendResult::ParamError;
    {
        plat::sync::CriticalGuard g;
        res = scheduler_.pushNormal(frame, true);
    }
    kickNext();
    return res;
}

bool GaiaLink::enableDelivered() const noexcept
{
    plat::sync::CriticalGuard g;
    return enable_completed_ != enable_baseline_;
}

bool GaiaLink::stopDelivered() const noexcept
{
    plat::sync::CriticalGuard g;
    return stop_completed_ != stop_baseline_;
}

void GaiaLink::onTxCompleteStatic(void* ctx) noexcept
{
    if (ctx != nullptr)
    {
        static_cast<GaiaLink*>(ctx)->onTxComplete();
    }
}

void GaiaLink::onTxComplete() noexcept
{
    tx_busy_ = false;
    if (in_flight_ == InFlight::Enable)
    {
        enable_completed_++;
        enable_wire_ms_ = now_ms_;
    }
    else if (in_flight_ == InFlight::Stop)
    {
        stop_completed_++;
        stop_wire_ms_ = now_ms_;
    }
    in_flight_ = InFlight::None;

    if (start_delay_ != nullptr)
    {
        gap_done_ = false;
        start_delay_(delay_ctx_);
    }
    else
    {
        gap_done_ = true;
    }
}

void GaiaLink::onDelayTimerElapsed() noexcept
{
    gap_done_ = true;
    kickNext();
}

GaiaLink::InFlight GaiaLink::classifyFrame(const uint8_t frame[gaia_protocol::kFrameLen]) const noexcept
{
    if ((frame[4] == dev_id_) && (frame[5] == 0U) && (frame[6] == 0U) && (frame[7] == 0U))
    {
        if (frame[14] == gaia_protocol::kCmdEnable)  { return InFlight::Enable; }
        if (frame[14] == gaia_protocol::kCmdDisable) { return InFlight::Stop; }
    }
    return InFlight::None;
}

void GaiaLink::kickNext() noexcept
{
    uint8_t  frame[gaia_protocol::kFrameLen];
    uint16_t len = static_cast<uint16_t>(gaia_protocol::kFrameLen);

    {
        plat::sync::CriticalGuard g;
        if (tx_busy_ || !gap_done_)
        {
            return;
        }

        if (scheduler_.hasStopPending())
        {
            has_pending_ = false;
            if (scheduler_.popNext(now_ms_, frame) == TxPopResult::None)
            {
                return;
            }
        }
        else if (has_pending_)
        {
            len = (pending_len_ <= gaia_protocol::kFrameLen)
                      ? pending_len_
                      : static_cast<uint16_t>(gaia_protocol::kFrameLen);
            std::memcpy(frame, pending_frame_, len);
            has_pending_ = false;
        }
        else
        {
            if (scheduler_.popNext(now_ms_, frame) == TxPopResult::None)
            {
                return;
            }
        }

        tx_busy_   = true;
        in_flight_ = classifyFrame(frame);
    }

    const UartBus_Result_t r = UartBus_TransmitAsync(&bus_, frame, len);
    if (r != UART_BUS_OK)
    {
        plat::sync::CriticalGuard g;
        tx_busy_   = false;
        in_flight_ = InFlight::None;
        if (r == UART_BUS_ERR_BUSY)
        {
            std::memcpy(pending_frame_, frame, len);
            pending_len_ = len;
            has_pending_ = true;
            tx_busy_count_++;
        }
        else
        {
            scheduler_.setBlocked(true, TxBlockReason::HardwareError);
        }
    }
}

} // namespace sdk::motor::detail
