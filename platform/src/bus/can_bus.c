/*!
    \file       can_bus.c
    \brief      通用极简 CAN / CAN-FD 链路看护与收发状态机实现 (纯 C11)
*/
#include "plat/bus/can_bus.h"
#include <string.h>

static CanBus_TxEvent_t canBusPollTxState(CanBus_t *p_bus, uint32_t now_ms)
{
    const CanHwOps_t *hw  = p_bus->config.hw_ops;
    void             *ctx = p_bus->config.hw_ctx;

    bool hw_aborted = false;
    if (hw->is_tx_complete(ctx, &hw_aborted))
    {
        hw->clear_tx_inactive(ctx);
        const bool ok   = !hw_aborted && (p_bus->tx_state == CAN_BUS_TX_STATE_BUSY);
        p_bus->tx_state = CAN_BUS_TX_STATE_IDLE;
        if (ok)
        {
            p_bus->stats.tx_complete_count++;
            return CAN_BUS_TX_EVENT_SENT;
        }
        return CAN_BUS_TX_EVENT_FAILED;
    }

    const uint32_t elapsed = (uint32_t)(now_ms - p_bus->tx_start_ms);
    if ((p_bus->tx_state == CAN_BUS_TX_STATE_BUSY) && (elapsed >= (uint32_t)p_bus->tx_timeout_ms))
    {
        hw->abort_tx(ctx);
        p_bus->stats.tx_timeout_count++;
        p_bus->tx_state = CAN_BUS_TX_STATE_ABORTING;
        return CAN_BUS_TX_EVENT_NONE;
    }

    if ((p_bus->tx_state == CAN_BUS_TX_STATE_ABORTING) &&
        (elapsed >= ((uint32_t)p_bus->tx_timeout_ms + (uint32_t)PLAT_CAN_BUS_HARD_CLEAR_GRACE_MS)))
    {
        hw->clear_tx_inactive(ctx);
        p_bus->tx_state = CAN_BUS_TX_STATE_IDLE;
        return CAN_BUS_TX_EVENT_FAILED;
    }

    return CAN_BUS_TX_EVENT_NONE;
}

bool CanBus_Init(CanBus_t *p_bus, const CanBus_Config_t *p_cfg)
{
    if (p_bus == NULL)
    {
        return false;
    }

    memset(p_bus, 0, sizeof(CanBus_t));
    p_bus->tx_timeout_ms = (uint16_t)PLAT_CAN_BUS_DEFAULT_TX_TIMEOUT_MS;
    p_bus->tx_state      = CAN_BUS_TX_STATE_IDLE;

    if ((p_cfg == NULL) || !CanHw_IsValid(p_cfg->hw_ops))
    {
        return false;
    }

    p_bus->config         = *p_cfg;
    p_bus->stats.clock_hz = p_bus->config.hw_ops->get_clock_hz(p_bus->config.hw_ctx);
    p_bus->stats.init_ok  = (p_bus->stats.clock_hz > 0U);
    if (p_bus->stats.init_ok)
    {
        p_bus->config.hw_ops->arm_rx(p_bus->config.hw_ctx);
        return true;
    }
    return false;
}

bool CanBus_PollRx(CanBus_t *p_bus, CanBusFrame_t *p_out_frame)
{
    if ((p_bus == NULL) || (!p_bus->stats.init_ok) || (p_out_frame == NULL))
    {
        return false;
    }

    bool is_overrun = false;
    bool is_remote  = false;
    if (!p_bus->config.hw_ops->poll_rx(p_bus->config.hw_ctx, p_out_frame, &is_overrun, &is_remote))
    {
        return false;
    }

    if (is_overrun)
    {
        p_bus->stats.rx_overrun_count++;
    }
    if (is_remote)
    {
        p_bus->stats.rx_remote_count++;
        return false;
    }
    return true;
}

bool CanBus_SubmitTx(CanBus_t            *p_bus,
                     const CanBusFrame_t *p_frame,
                     uint32_t             now_ms,
                     uint16_t             timeout_ms)
{
    if ((p_bus == NULL) || (!p_bus->stats.init_ok) || (p_frame == NULL) ||
        (p_bus->tx_state != CAN_BUS_TX_STATE_IDLE))
    {
        return false;
    }

    p_bus->config.hw_ops->submit_tx(p_bus->config.hw_ctx, p_frame);
    p_bus->tx_start_ms   = now_ms;
    p_bus->tx_timeout_ms = (timeout_ms != 0U) ? timeout_ms : (uint16_t)PLAT_CAN_BUS_DEFAULT_TX_TIMEOUT_MS;
    p_bus->tx_state      = CAN_BUS_TX_STATE_BUSY;
    p_bus->stats.tx_submit_count++;
    return true;
}

void CanBus_AbortTx(CanBus_t *p_bus)
{
    if ((p_bus == NULL) || (!p_bus->stats.init_ok))
    {
        return;
    }
    if (p_bus->tx_state == CAN_BUS_TX_STATE_BUSY)
    {
        p_bus->config.hw_ops->abort_tx(p_bus->config.hw_ctx);
        p_bus->tx_state = CAN_BUS_TX_STATE_ABORTING;
    }
}

CanBus_StepResult_t CanBus_Step(CanBus_t *p_bus, uint32_t now_ms)
{
    CanBus_StepResult_t res = {CAN_BUS_EDGE_NONE, CAN_BUS_TX_EVENT_NONE};
    if ((p_bus == NULL) || (!p_bus->stats.init_ok))
    {
        return res;
    }

    const CanHwOps_t *hw  = p_bus->config.hw_ops;
    void             *ctx = p_bus->config.hw_ctx;

    const bool raw_bus_off = hw->is_bus_off(ctx);
    if (raw_bus_off && !p_bus->bus_off)
    {
        p_bus->bus_off = true;
        res.bus        = CAN_BUS_EDGE_ENTERED_BUS_OFF;
    }
    else if (!raw_bus_off && p_bus->bus_off)
    {
        p_bus->bus_off = false;
        hw->arm_rx(ctx);
        res.bus        = CAN_BUS_EDGE_RECOVERED;
    }
    hw->get_error_regs(ctx, &p_bus->stats.error_status, &p_bus->stats.error_counter);

    if (((res.bus != CAN_BUS_EDGE_NONE) || raw_bus_off) && (p_bus->tx_state != CAN_BUS_TX_STATE_IDLE))
    {
        hw->clear_tx_inactive(ctx);
        p_bus->tx_state = CAN_BUS_TX_STATE_IDLE;
        res.tx          = CAN_BUS_TX_EVENT_FAILED;
        return res;
    }

    if (p_bus->tx_state != CAN_BUS_TX_STATE_IDLE)
    {
        res.tx = canBusPollTxState(p_bus, now_ms);
    }
    return res;
}

bool CanBus_IsTxBusy(const CanBus_t *p_bus)
{
    if (p_bus == NULL)
    {
        return false;
    }
    return p_bus->tx_state != CAN_BUS_TX_STATE_IDLE;
}

void CanBus_GetStats(const CanBus_t *p_bus, CanBus_Stats_t *p_out_stats)
{
    if ((p_bus != NULL) && (p_out_stats != NULL))
    {
        *p_out_stats = p_bus->stats;
    }
}
