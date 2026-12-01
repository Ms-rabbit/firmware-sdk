/*!
    \file       fake_can_hw.hpp
    \brief      零全局状态的内存 CAN / CAN-FD 硬件控制器仿真器
*/
#pragma once

#include "plat/bus/can_bus_hw.h"
#include <cstdint>
#include <deque>
#include <vector>

namespace test {

class FakeCanHw final {
public:
    struct RxEntry {
        CanBusFrame_t frame{};
        bool          overrun{false};
        bool          remote{false};
    };

    uint32_t                   clock_hz{80000000U};
    bool                       bus_off{false};
    bool                       auto_complete_tx{false};
    bool                       suppress_abort_complete{false}; /*!< 模拟硬件挂死不响应 abort，测试硬清兜底 */
    uint32_t                   arm_rx_calls{0U};
    uint32_t                   abort_tx_calls{0U};
    uint32_t                   clear_inactive_calls{0U};
    uint32_t                   err_status{0U};
    uint32_t                   err_counter{0U};
    bool                       tx_active{false};
    bool                       tx_done{false};
    bool                       tx_aborted{false};
    CanBusFrame_t              inflight_tx{};
    std::deque<RxEntry>        rx_queue{};
    std::vector<CanBusFrame_t> tx_history{};

    void injectRx(const CanBusFrame_t& f, bool overrun = false, bool remote = false)
    {
        rx_queue.push_back(RxEntry{f, overrun, remote});
    }

    void finishTxAck()
    {
        if (tx_active)
        {
            tx_active  = false;
            tx_done    = true;
            tx_aborted = false;
        }
    }

    static uint32_t opGetClockHz(void* ctx)
    {
        return static_cast<FakeCanHw*>(ctx)->clock_hz;
    }

    static void opArmRx(void* ctx)
    {
        static_cast<FakeCanHw*>(ctx)->arm_rx_calls++;
    }

    static bool opPollRx(void* ctx, CanBusFrame_t* out_frame, bool* out_overrun, bool* out_remote)
    {
        auto* self = static_cast<FakeCanHw*>(ctx);
        if (self->rx_queue.empty())
        {
            return false;
        }
        const RxEntry item = self->rx_queue.front();
        self->rx_queue.pop_front();
        *out_frame   = item.frame;
        *out_overrun = item.overrun;
        *out_remote  = item.remote;
        return true;
    }

    static void opSubmitTx(void* ctx, const CanBusFrame_t* frame)
    {
        auto* self        = static_cast<FakeCanHw*>(ctx);
        self->inflight_tx = *frame;
        self->tx_history.push_back(*frame);
        if (self->auto_complete_tx)
        {
            self->tx_active  = false;
            self->tx_done    = true;
            self->tx_aborted = false;
        }
        else
        {
            self->tx_active  = true;
            self->tx_done    = false;
            self->tx_aborted = false;
        }
    }

    static bool opIsTxComplete(void* ctx, bool* out_aborted)
    {
        auto* self = static_cast<FakeCanHw*>(ctx);
        if (!self->tx_done)
        {
            *out_aborted = false;
            return false;
        }
        *out_aborted     = self->tx_aborted;
        self->tx_done    = false;
        self->tx_aborted = false;
        return true;
    }

    static void opClearTxInactive(void* ctx)
    {
        auto* self = static_cast<FakeCanHw*>(ctx);
        self->clear_inactive_calls++;
        self->tx_active  = false;
        self->tx_done    = false;
        self->tx_aborted = false;
    }

    static void opAbortTx(void* ctx)
    {
        auto* self = static_cast<FakeCanHw*>(ctx);
        self->abort_tx_calls++;
        if (self->tx_active && !self->suppress_abort_complete)
        {
            self->tx_active  = false;
            self->tx_done    = true;
            self->tx_aborted = true;
        }
    }

    static bool opIsBusOff(void* ctx)
    {
        return static_cast<FakeCanHw*>(ctx)->bus_off;
    }

    static void opGetErrorRegs(void* ctx, uint32_t* out_err_stat, uint32_t* out_err_cnt)
    {
        auto* self    = static_cast<FakeCanHw*>(ctx);
        *out_err_stat = self->err_status;
        *out_err_cnt  = self->err_counter;
    }

    static constexpr CanHwOps_t kOps = {
        &FakeCanHw::opGetClockHz,
        &FakeCanHw::opArmRx,
        &FakeCanHw::opPollRx,
        &FakeCanHw::opSubmitTx,
        &FakeCanHw::opIsTxComplete,
        &FakeCanHw::opClearTxInactive,
        &FakeCanHw::opAbortTx,
        &FakeCanHw::opIsBusOff,
        &FakeCanHw::opGetErrorRegs,
    };
};

} // namespace test
