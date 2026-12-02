/*!
    \file       telemetry_schedulers.hpp
    \brief      协议无关周期遥测调度原语：无漂移网格步进 / PhasedGrid / FaultEdgeTracker / HeartbeatScheduler (C++17)
    \details    Layer 1 Platform 纯算法调度原语，零线协议、零板级快照、零 RTOS 与零堆分配依赖，
                可直接复用于任意 CAN-FD / UART / Ethernet 周期上报与边沿告警场景。
*/
#pragma once

#include "plat/base/time_wrap.hpp"
#include <cstdint>
#include <cstring>

namespace plat::comm {

/*! \brief 32 位微秒时间网格无漂移步进（支持回绕与长时间阻塞补齐） */
inline uint32_t advanceGridUs(uint32_t due_us, uint32_t now_us, uint32_t period_us) noexcept
{
    if (period_us == 0U)
    {
        return now_us;
    }
    return due_us + (((now_us - due_us) / period_us) + 1U) * period_us;
}

/* =========================================================================
 * 1. PhasedGrid<kMaxChannels> : 多通道周期调度网格（1/N 均分错相 + 多速率轮询）
 * ========================================================================= */
template <uint8_t kMaxChannels>
class PhasedGrid final {
    static_assert(kMaxChannels >= 1U, "PhasedGrid kMaxChannels must be >= 1");

public:
    void reset() noexcept
    {
        bound_session_ = 0U;
        seen_gen_      = 0U;
        std::memset(due_us_, 0, sizeof(due_us_));
        std::memset(sequence_, 0, sizeof(sequence_));
        cursor_      = 0U;
        initialized_ = false;
    }

    /*! \brief 多通道同速率 1/N 均匀错相调度（如 4 路应变片 1/4 周期错相上报） */
    bool nextUniform(uint32_t  session_id,
                     uint32_t  generation,
                     uint32_t  now_us,
                     uint16_t  phase_us,
                     uint16_t  rate_hz,
                     uint8_t   active_count,
                     uint8_t&  out_channel,
                     uint16_t& out_seq) noexcept
    {
        if ((rate_hz == 0U) || (active_count == 0U) || (active_count > kMaxChannels))
        {
            return false;
        }

        const uint32_t period_us = 1000000U / rate_hz;
        if (!initialized_ || (seen_gen_ != generation))
        {
            if (bound_session_ != session_id)
            {
                std::memset(sequence_, 0, sizeof(sequence_));
            }
            bound_session_ = session_id;
            seen_gen_      = generation;
            initialized_   = true;
            cursor_        = 0U;
            for (uint8_t i = 0U; i < active_count; ++i)
            {
                due_us_[i] = now_us + phase_us + (period_us * i) / active_count;
            }
        }

        for (uint8_t i = 0U; i < active_count; ++i)
        {
            const uint8_t c = static_cast<uint8_t>((cursor_ + i) % active_count);
            if (plat::base::isTimeDue(now_us, due_us_[c]))
            {
                out_channel = c;
                out_seq     = sequence_[c]++;
                due_us_[c]  = advanceGridUs(due_us_[c], now_us, period_us);
                cursor_     = static_cast<uint8_t>((c + 1U) % active_count);
                return true;
            }
        }
        return false;
    }

    /*! \brief 多通道独立速率共相位轮询调度（如电机反馈与角度传感器双路交替） */
    bool nextMultiRate(uint32_t        session_id,
                       uint32_t        generation,
                       uint32_t        now_us,
                       uint16_t        phase_us,
                       const uint16_t* rates_hz,
                       uint8_t         active_count,
                       uint8_t&        out_channel,
                       uint16_t&       out_seq) noexcept
    {
        if ((rates_hz == nullptr) || (active_count == 0U) || (active_count > kMaxChannels))
        {
            return false;
        }

        if (!initialized_ || (seen_gen_ != generation))
        {
            if (bound_session_ != session_id)
            {
                std::memset(sequence_, 0, sizeof(sequence_));
            }
            bound_session_ = session_id;
            seen_gen_      = generation;
            initialized_   = true;
            cursor_        = 0U;
            for (uint8_t i = 0U; i < active_count; ++i)
            {
                due_us_[i] = now_us + phase_us;
            }
        }

        for (uint8_t i = 0U; i < active_count; ++i)
        {
            const uint8_t c = static_cast<uint8_t>((cursor_ + i) % active_count);
            if ((rates_hz[c] != 0U) && plat::base::isTimeDue(now_us, due_us_[c]))
            {
                const uint32_t period_us = 1000000U / rates_hz[c];
                out_channel              = c;
                out_seq                  = sequence_[c]++;
                due_us_[c]               = advanceGridUs(due_us_[c], now_us, period_us);
                cursor_                  = static_cast<uint8_t>((c + 1U) % active_count);
                return true;
            }
        }
        return false;
    }

private:
    uint32_t bound_session_{0U};
    uint32_t seen_gen_{0U};
    uint32_t due_us_[kMaxChannels]{};
    uint16_t sequence_[kMaxChannels]{};
    uint8_t  cursor_{0U};
    bool     initialized_{false};
};

/* =========================================================================
 * 2. FaultEdgeTracker : 协议无关故障位图/状态边沿触发与最小上报间隔限频器
 * ========================================================================= */
class FaultEdgeTracker final {
public:
    void reset() noexcept
    {
        report_bits_ = 0U;
        due_ms_      = 0U;
        sequence_    = 0U;
        last_state_  = 0U;
    }

    /*! \brief 判断当前时刻是否应触发一次故障边沿上报，并输出本次序号（须在编码成功后调用 commit） */
    bool shouldEmit(uint32_t  now_ms,
                    uint32_t  fault_bits,
                    uint8_t   node_state,
                    bool      is_active_fault_state,
                    uint16_t& out_seq) noexcept
    {
        if ((fault_bits == report_bits_) && (node_state == last_state_))
        {
            return false;
        }
        if (!plat::base::isTimeDue(now_ms, due_ms_))
        {
            return false;
        }
        if ((fault_bits == 0U) && !is_active_fault_state)
        {
            last_state_  = node_state;
            report_bits_ = 0U;
            return false;
        }
        out_seq = sequence_;
        return true;
    }

    /*! \brief 上报帧编码/提交成功后推进序号、基线状态与最小间隔冷却窗口 */
    void commit(uint32_t now_ms,
                uint16_t min_interval_ms,
                uint32_t fault_bits,
                uint8_t  node_state) noexcept
    {
        sequence_++;
        report_bits_ = fault_bits;
        last_state_  = node_state;
        due_ms_      = now_ms + min_interval_ms;
    }

private:
    uint32_t report_bits_{0U};
    uint32_t due_ms_{0U};
    uint16_t sequence_{0U};
    uint8_t  last_state_{0U};
};

/* =========================================================================
 * 3. HeartbeatScheduler : 协议无关周期心跳节拍与序号调度器
 * ========================================================================= */
class HeartbeatScheduler final {
public:
    void reset() noexcept
    {
        due_ms_   = 0U;
        sequence_ = 0U;
        started_  = false;
    }

    /*! \brief 判断当前时刻是否到达心跳发送点（首拍立即触发），并输出本次序号 */
    bool isDue(uint32_t now_ms, uint16_t& out_seq) const noexcept
    {
        if (started_ && !plat::base::isTimeDue(now_ms, due_ms_))
        {
            return false;
        }
        out_seq = sequence_;
        return true;
    }

    /*! \brief 心跳帧编码/提交成功后推进序号并排定下一次触发时刻 */
    void commit(uint32_t now_ms, uint16_t period_ms) noexcept
    {
        sequence_++;
        started_ = true;
        due_ms_  = now_ms + period_ms;
    }

private:
    uint32_t due_ms_{0U};
    uint16_t sequence_{0U};
    bool     started_{false};
};

} // namespace plat::comm
