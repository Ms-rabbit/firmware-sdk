/*!
    \file       tx_scheduler.hpp
    \brief      通用无厂商三优先级定长帧发送调度仲裁器模板 (C++17, Header-Only, 零堆分配)
    \details    1. 优先级仲裁：Stop 无条件抢发并阻断 > 濒死 Target 抢发 > 10:1 信用防饿死 Normal FIFO > 常规 Target > Normal FIFO；
                2. 完全厂商无关：通过模板参数指定帧长与 FIFO 深度，通过 pushNormal(..., allow_when_stopped) 表达阻断放行策略；
                3. 全 32 位时间戳回绕安全（基于 plat/base/time_wrap.hpp）。
*/
#pragma once

#include "plat/base/time_wrap.hpp"
#include "sdk/motor/motor_types.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace sdk::motor {

enum class TxBlockReason : uint8_t {
    None = 0U,
    StopCmd,
    HardwareError,
    WatchdogTimeout,
};

enum class TxPopResult : uint8_t {
    None = 0U,
    StopFrame,
    TargetFrame,
    NormalFrame,
};

template <std::size_t kFrameLen, std::size_t kFifoDepth = 16U>
class TxScheduler {
    static_assert(kFrameLen > 0U, "kFrameLen must be > 0");
    static_assert((kFifoDepth > 0U) && (kFifoDepth <= 255U), "kFifoDepth must be in [1, 255]");

public:
    static constexpr std::size_t kFrameSize        = kFrameLen;
    static constexpr std::size_t kNormalDepth      = kFifoDepth;
    static constexpr uint32_t    kBurstLimit       = 10U;
    static constexpr uint32_t    kDeadlineMarginMs = 1U;

    TxScheduler() noexcept { reset(); }

    void reset() noexcept
    {
        fifo_head_            = 0U;
        fifo_count_           = 0U;
        stop_pending_         = false;
        target_pending_       = false;
        is_blocked_           = false;
        target_tx_enabled_    = true;
        block_reason_         = TxBlockReason::None;
        active_generation_    = 0U;
        target_tx_generation_ = 0U;
        target_deadline_ms_   = 0U;
        target_burst_count_   = 0U;
        replaced_count_       = 0U;
        expired_count_        = 0U;
        dropped_count_        = 0U;
    }

    SendResult pushStop(const uint8_t* p_frame) noexcept
    {
        if (p_frame == nullptr)
        {
            return SendResult::ParamError;
        }
        std::memcpy(stop_slot_.data(), p_frame, kFrameLen);
        stop_pending_      = true;
        target_tx_enabled_ = false;
        setBlocked(true, TxBlockReason::StopCmd);
        flushTarget();
        flushNormal();
        return SendResult::Queued;
    }

    SendResult pushTarget(const uint8_t* p_frame,
                          uint32_t       generation,
                          uint32_t       deadline_ms,
                          uint32_t       now_ms) noexcept
    {
        if (p_frame == nullptr)
        {
            return SendResult::ParamError;
        }
        if (is_blocked_ || !target_tx_enabled_)
        {
            return SendResult::Blocked;
        }
        if (isStrictlyAfter(now_ms, deadline_ms))
        {
            expired_count_++;
            return SendResult::Expired;
        }
        if ((active_generation_ != 0U) && !isStrictlyAfter(generation, active_generation_))
        {
            dropped_count_++;
            return SendResult::Dropped;
        }

        const SendResult res = target_pending_ ? SendResult::Overwritten : SendResult::Queued;
        if (target_pending_)
        {
            replaced_count_++;
        }

        std::memcpy(target_slot_.data(), p_frame, kFrameLen);
        active_generation_  = generation;
        target_deadline_ms_ = deadline_ms;
        target_pending_     = true;
        return res;
    }

    /*! \brief 入队普通帧（allow_when_stopped=true 允许在 StopCmd 阻断态继续发配置/回滚帧，硬件故障仍阻断） */
    SendResult pushNormal(const uint8_t* p_frame, bool allow_when_stopped = false) noexcept
    {
        if (p_frame == nullptr)
        {
            return SendResult::ParamError;
        }
        if (is_blocked_)
        {
            const bool allow = allow_when_stopped && (block_reason_ != TxBlockReason::HardwareError);
            if (!allow)
            {
                return SendResult::Blocked;
            }
        }
        if (fifo_count_ >= kFifoDepth)
        {
            dropped_count_++;
            return SendResult::Dropped;
        }

        const uint8_t tail = static_cast<uint8_t>((fifo_head_ + fifo_count_) % kFifoDepth);
        std::memcpy(normal_fifo_[tail].data(), p_frame, kFrameLen);
        fifo_count_++;
        return SendResult::Queued;
    }

    SendResult enableTargetTx(uint32_t generation) noexcept
    {
        if (generation == 0U)
        {
            return SendResult::ParamError;
        }
        if (stop_pending_)
        {
            return SendResult::Busy;
        }
        if (is_blocked_ && ((block_reason_ == TxBlockReason::HardwareError) || (target_tx_generation_ == generation)))
        {
            return SendResult::Blocked;
        }
        if (target_tx_enabled_ && (target_tx_generation_ == generation))
        {
            return SendResult::Queued;
        }

        target_pending_       = false;
        target_tx_generation_ = generation;
        is_blocked_           = false;
        block_reason_         = TxBlockReason::None;
        target_tx_enabled_    = true;
        return SendResult::Queued;
    }

    TxPopResult popNext(uint32_t now_ms, uint8_t* p_out_frame) noexcept
    {
        if (p_out_frame == nullptr)
        {
            return TxPopResult::None;
        }

        /* 优先级 0：急停无条件抢发 */
        if (stop_pending_)
        {
            std::memcpy(p_out_frame, stop_slot_.data(), kFrameLen);
            stop_pending_ = false;
            return TxPopResult::StopFrame;
        }

        /* 优先级 1：濒死紧急目标帧（32 位回绕安全） */
        const uint32_t near_deadline = static_cast<uint32_t>(now_ms + kDeadlineMarginMs);
        if (target_pending_ && plat::base::isTimeDue(near_deadline, target_deadline_ms_))
        {
            if (isStrictlyAfter(now_ms, target_deadline_ms_))
            {
                target_pending_ = false;
                expired_count_++;
            }
            else
            {
                std::memcpy(p_out_frame, target_slot_.data(), kFrameLen);
                target_pending_ = false;
                return TxPopResult::TargetFrame;
            }
        }

        /* 优先级 2：10:1 防饿死信用让渡给 Normal FIFO */
        if ((target_burst_count_ >= kBurstLimit) && (fifo_count_ > 0U))
        {
            std::memcpy(p_out_frame, normal_fifo_[fifo_head_].data(), kFrameLen);
            fifo_head_          = static_cast<uint8_t>((fifo_head_ + 1U) % kFifoDepth);
            fifo_count_--;
            target_burst_count_ = 0U;
            return TxPopResult::NormalFrame;
        }

        /* 优先级 3：常规高频 TargetFrame */
        if (target_pending_)
        {
            if (!isStrictlyAfter(now_ms, target_deadline_ms_))
            {
                std::memcpy(p_out_frame, target_slot_.data(), kFrameLen);
                target_pending_ = false;
                target_burst_count_++;
                return TxPopResult::TargetFrame;
            }
            target_pending_ = false;
            expired_count_++;
        }

        /* 优先级 4：普通 FIFO */
        if (fifo_count_ > 0U)
        {
            std::memcpy(p_out_frame, normal_fifo_[fifo_head_].data(), kFrameLen);
            fifo_head_ = static_cast<uint8_t>((fifo_head_ + 1U) % kFifoDepth);
            fifo_count_--;
            return TxPopResult::NormalFrame;
        }

        return TxPopResult::None;
    }

    void setBlocked(bool blocked, TxBlockReason reason = TxBlockReason::StopCmd) noexcept
    {
        is_blocked_   = blocked;
        block_reason_ = blocked ? reason : TxBlockReason::None;
    }

    void clearBlock() noexcept
    {
        is_blocked_         = false;
        target_tx_enabled_  = true;
        block_reason_       = TxBlockReason::None;
        target_burst_count_ = 0U;
        target_pending_     = false;
        stop_pending_       = false;
    }

    void flushTarget() noexcept { target_pending_ = false; }
    void flushNormal() noexcept
    {
        fifo_head_  = 0U;
        fifo_count_ = 0U;
    }

    bool          isBlocked() const noexcept        { return is_blocked_; }
    bool          isTargetTxEnabled() const noexcept { return target_tx_enabled_; }
    TxBlockReason blockReason() const noexcept      { return block_reason_; }
    uint32_t      replacedCount() const noexcept    { return replaced_count_; }
    uint32_t      expiredCount() const noexcept     { return expired_count_; }
    uint32_t      droppedCount() const noexcept     { return dropped_count_; }
    uint8_t       fifoCount() const noexcept        { return fifo_count_; }
    bool          hasTargetPending() const noexcept { return target_pending_; }
    bool          hasStopPending() const noexcept   { return stop_pending_; }

private:
    static constexpr bool isStrictlyAfter(uint32_t now_ms, uint32_t ref_ms) noexcept
    {
        return static_cast<int32_t>(now_ms - ref_ms) > 0;
    }

    std::array<uint8_t, kFrameLen>                         stop_slot_{};
    std::array<uint8_t, kFrameLen>                         target_slot_{};
    std::array<std::array<uint8_t, kFrameLen>, kFifoDepth> normal_fifo_{};

    uint8_t       fifo_head_{0U};
    uint8_t       fifo_count_{0U};
    bool          stop_pending_{false};
    bool          target_pending_{false};
    bool          is_blocked_{false};
    bool          target_tx_enabled_{true};
    TxBlockReason block_reason_{TxBlockReason::None};

    uint32_t active_generation_{0U};
    uint32_t target_tx_generation_{0U};
    uint32_t target_deadline_ms_{0U};
    uint32_t target_burst_count_{0U};

    uint32_t replaced_count_{0U};
    uint32_t expired_count_{0U};
    uint32_t dropped_count_{0U};
};

} // namespace sdk::motor
