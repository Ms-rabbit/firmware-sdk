/*!
    \file       uart_bus.c
    \brief      通用无 OS 依赖 UART DMA 逻辑总线中间件实现 (纯 C11)
*/
#include "plat/bus/uart_bus.h"
#include <string.h>

#if !defined(__STDC_NO_ATOMICS__) && defined(__STDC_VERSION__) && (__STDC_VERSION__ >= 201112L)
#include <stdatomic.h>
#endif

#define UART_BUS_RING_STORAGE_LEN ((size_t)(PLAT_UART_BUS_RX_STREAM_BUF_SIZE + 1U))

/* =========================================================================
 * 1. 零 OS 依赖短临界区、内存屏障与环形缓冲辅助
 * ========================================================================= */

static inline void uartBusAcquireBarrier(void)
{
#if !defined(__STDC_NO_ATOMICS__) && defined(__STDC_VERSION__) && (__STDC_VERSION__ >= 201112L)
    atomic_thread_fence(memory_order_acquire);
#elif defined(__GNUC__) || defined(__clang__)
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
#endif
}

static inline void uartBusReleaseBarrier(void)
{
#if !defined(__STDC_NO_ATOMICS__) && defined(__STDC_VERSION__) && (__STDC_VERSION__ >= 201112L)
    atomic_thread_fence(memory_order_release);
#elif defined(__GNUC__) || defined(__clang__)
    __atomic_thread_fence(__ATOMIC_RELEASE);
#endif
}

static inline uint32_t uartBusIrqLock(void)
{
#if defined(__GNUC__) && (defined(__arm__) || defined(__thumb__))
    uint32_t primask = 0U;
    __asm__ volatile("MRS %0, primask" : "=r"(primask));
    __asm__ volatile("cpsid i" : : : "memory");
    return primask;
#else
    return 0U;
#endif
}

static inline void uartBusIrqUnlock(uint32_t saved_mask)
{
#if defined(__GNUC__) && (defined(__arm__) || defined(__thumb__))
    __asm__ volatile("MSR primask, %0" : : "r"(saved_mask) : "memory");
#else
    (void)saved_mask;
#endif
}

static inline uint16_t uartBusCalcDelta(uint16_t last_pos, uint16_t current_pos, uint16_t buf_size)
{
    if (current_pos >= last_pos)
    {
        return (uint16_t)(current_pos - last_pos);
    }
    return (uint16_t)((buf_size - last_pos) + current_pos);
}

static inline size_t uartBusRingCount(size_t head, size_t tail)
{
    if (head >= tail)
    {
        return head - tail;
    }
    return (UART_BUS_RING_STORAGE_LEN - tail) + head;
}

static inline size_t uartBusRingNext(size_t idx)
{
    idx++;
    return (idx >= UART_BUS_RING_STORAGE_LEN) ? 0U : idx;
}

/* =========================================================================
 * 2. 公共 API 实现
 * ========================================================================= */

UartBus_Result_t UartBus_Init(UartBus_t *p_bus, const UartBus_Config_t *p_cfg)
{
    if ((p_bus == NULL) || (p_cfg == NULL) || !UartHw_IsValid(p_cfg->hw_ops))
    {
        return UART_BUS_ERR_PARAM;
    }

    memset(p_bus, 0, sizeof(UartBus_t));
    p_bus->config         = *p_cfg;
    p_bus->tx_state       = UART_BUS_TX_STATE_IDLE;
    p_bus->is_initialized = true;
    p_bus->is_started     = false;
    return UART_BUS_OK;
}

UartBus_Result_t UartBus_Start(UartBus_t *p_bus)
{
    if ((p_bus == NULL) || (!p_bus->is_initialized))
    {
        return UART_BUS_ERR_PARAM;
    }
    if (p_bus->is_started)
    {
        return UART_BUS_OK;
    }

    if (!p_bus->config.hw_ops->start_rx_dma(p_bus->config.hw_ctx,
                                            p_bus->dma_rx_buf,
                                            (uint16_t)PLAT_UART_BUS_RX_DMA_BUF_SIZE))
    {
        return UART_BUS_ERR_HARDWARE;
    }

    p_bus->is_started = true;
    return UART_BUS_OK;
}

UartBus_Result_t UartBus_Stop(UartBus_t *p_bus)
{
    if ((p_bus == NULL) || (!p_bus->is_initialized))
    {
        return UART_BUS_ERR_PARAM;
    }
    p_bus->is_started = false;
    return UART_BUS_OK;
}

bool UartBus_IsInitialized(const UartBus_t *p_bus)
{
    return (p_bus != NULL) && p_bus->is_initialized;
}

bool UartBus_IsReady(const UartBus_t *p_bus)
{
    return (p_bus != NULL) && p_bus->is_initialized && p_bus->is_started;
}

UartBus_Result_t UartBus_TransmitAsync(UartBus_t *p_bus, const uint8_t *p_data, size_t len)
{
    if ((p_bus == NULL) || (!p_bus->is_initialized) || (!p_bus->is_started) ||
        (p_data == NULL) || (len == 0U) || (len > PLAT_UART_BUS_TX_BUF_SIZE))
    {
        return UART_BUS_ERR_PARAM;
    }

    const uint32_t irq_mask = uartBusIrqLock();
    if (p_bus->tx_state == UART_BUS_TX_STATE_DMA_BUSY)
    {
        p_bus->stats.tx_busy_rejected++;
        uartBusIrqUnlock(irq_mask);
        return UART_BUS_ERR_BUSY;
    }
    p_bus->tx_state = UART_BUS_TX_STATE_DMA_BUSY;
    uartBusIrqUnlock(irq_mask);

    p_bus->last_tx_len = (uint16_t)len;
    memcpy(p_bus->dma_tx_buf, p_data, len);

    if (!p_bus->config.hw_ops->start_tx_dma(p_bus->config.hw_ctx, p_bus->dma_tx_buf, (uint16_t)len))
    {
        p_bus->tx_state = UART_BUS_TX_STATE_IDLE;
        return UART_BUS_ERR_HARDWARE;
    }
    return UART_BUS_OK;
}

bool UartBus_IsTxIdle(const UartBus_t *p_bus)
{
    return (UartBus_GetTxState(p_bus) == UART_BUS_TX_STATE_IDLE);
}

UartBus_TxState_t UartBus_GetTxState(const UartBus_t *p_bus)
{
    if ((p_bus == NULL) || (!p_bus->is_initialized))
    {
        return UART_BUS_TX_STATE_IDLE;
    }
    if (p_bus->tx_state == UART_BUS_TX_STATE_DMA_BUSY)
    {
        return UART_BUS_TX_STATE_DMA_BUSY;
    }
    if (p_bus->tx_state == UART_BUS_TX_STATE_WIRE_SHIFTING)
    {
        if (p_bus->config.hw_ops->is_wire_tx_complete(p_bus->config.hw_ctx))
        {
            ((UartBus_t *)p_bus)->tx_state = UART_BUS_TX_STATE_IDLE;
            return UART_BUS_TX_STATE_IDLE;
        }
        return UART_BUS_TX_STATE_WIRE_SHIFTING;
    }
    return UART_BUS_TX_STATE_IDLE;
}

UartBus_RxState_t UartBus_GetRxState(const UartBus_t *p_bus)
{
    if ((p_bus == NULL) || (!p_bus->is_initialized))
    {
        return UART_BUS_RX_STATE_EMPTY;
    }
    const size_t used = uartBusRingCount(p_bus->rx_head, p_bus->rx_tail);
    if (used == 0U)
    {
        return UART_BUS_RX_STATE_EMPTY;
    }
    if (used >= (size_t)PLAT_UART_BUS_RX_STREAM_BUF_SIZE)
    {
        return UART_BUS_RX_STATE_FULL;
    }
    return UART_BUS_RX_STATE_HAVE_DATA;
}

UartBus_Status_t UartBus_GetStatus(const UartBus_t *p_bus)
{
    UartBus_Status_t status;
    status.tx_state = UartBus_GetTxState(p_bus);
    status.rx_state = UartBus_GetRxState(p_bus);
    return status;
}

bool UartBus_IsWireTxComplete(const UartBus_t *p_bus)
{
    if ((p_bus == NULL) || (!p_bus->is_initialized))
    {
        return true;
    }
    return p_bus->config.hw_ops->is_wire_tx_complete(p_bus->config.hw_ctx);
}

size_t UartBus_ReadStream(UartBus_t *p_bus, uint8_t *p_dest, size_t max_len)
{
    if ((p_bus == NULL) || (!p_bus->is_initialized) || (p_dest == NULL) || (max_len == 0U))
    {
        return 0U;
    }

    size_t read_bytes = 0U;
    size_t tail       = p_bus->rx_tail;
    const size_t head = p_bus->rx_head;
    uartBusAcquireBarrier();

    while ((read_bytes < max_len) && (tail != head))
    {
        p_dest[read_bytes++] = p_bus->rx_ring_storage[tail];
        tail                 = uartBusRingNext(tail);
    }
    uartBusReleaseBarrier();
    p_bus->rx_tail = tail;
    return read_bytes;
}

size_t UartBus_ReadStreamTimed(UartBus_t *p_bus,
                               uint8_t *p_dest,
                               uint32_t *p_rx_timestamp_ms,
                               size_t max_len)
{
    const size_t bytes_read = UartBus_ReadStream(p_bus, p_dest, max_len);
    if ((bytes_read > 0U) && (p_rx_timestamp_ms != NULL) && p_bus->config.enable_timestamp)
    {
        *p_rx_timestamp_ms = p_bus->last_rx_timestamp_ms;
    }
    return bytes_read;
}

void UartBus_FlushRx(UartBus_t *p_bus)
{
    if ((p_bus == NULL) || (!p_bus->is_initialized))
    {
        return;
    }
    const uint32_t irq_mask = uartBusIrqLock();
    p_bus->rx_tail          = p_bus->rx_head;
    uartBusIrqUnlock(irq_mask);
}

void UartBus_RegisterTxCallback(UartBus_t *p_bus, UartBus_TxCpltCallback_t cb, void *user_ctx)
{
    if (p_bus != NULL)
    {
        p_bus->tx_cplt_cb = cb;
        p_bus->tx_cb_ctx  = user_ctx;
    }
}

void UartBus_RegisterRxNotifyCallback(UartBus_t *p_bus, UartBus_RxNotifyCallback_t cb, void *user_ctx)
{
    if (p_bus != NULL)
    {
        p_bus->rx_notify_cb = cb;
        p_bus->rx_cb_ctx    = user_ctx;
    }
}

void UartBus_GetStats(const UartBus_t *p_bus, UartBus_Stats_t *p_out_stats)
{
    if ((p_bus != NULL) && (p_out_stats != NULL))
    {
        *p_out_stats = p_bus->stats;
    }
}

void UartBus_ResetStats(UartBus_t *p_bus)
{
    if (p_bus != NULL)
    {
        memset(&p_bus->stats, 0, sizeof(UartBus_Stats_t));
    }
}

/* =========================================================================
 * 3. 中断服务注入实现
 * ========================================================================= */

void UartBus_OnTxComplete_ISR(UartBus_t *p_bus)
{
    if ((p_bus == NULL) || (!p_bus->is_initialized))
    {
        return;
    }

    p_bus->stats.tx_bytes_total += p_bus->last_tx_len;
    if (!p_bus->config.hw_ops->is_wire_tx_complete(p_bus->config.hw_ctx))
    {
        p_bus->tx_state = UART_BUS_TX_STATE_WIRE_SHIFTING;
    }
    else
    {
        p_bus->tx_state = UART_BUS_TX_STATE_IDLE;
    }

    if (p_bus->tx_cplt_cb != NULL)
    {
        p_bus->tx_cplt_cb(p_bus->tx_cb_ctx);
    }
}

void UartBus_OnRxIdle_ISR(UartBus_t *p_bus, uint32_t now_ms)
{
    if ((p_bus == NULL) || (!p_bus->is_initialized))
    {
        return;
    }

    p_bus->stats.rx_idle_events++;
    uint16_t current_cursor = p_bus->config.hw_ops->get_rx_dma_cursor(p_bus->config.hw_ctx);
    if (current_cursor >= (uint16_t)PLAT_UART_BUS_RX_DMA_BUF_SIZE)
    {
        current_cursor = 0U;
    }

    const uint16_t last_pos = p_bus->last_dma_cursor;
    if (current_cursor == last_pos)
    {
        return;
    }

    const uint16_t new_bytes = uartBusCalcDelta(last_pos, current_cursor, (uint16_t)PLAT_UART_BUS_RX_DMA_BUF_SIZE);
    p_bus->stats.rx_bytes_total += new_bytes;
    if (p_bus->config.enable_timestamp)
    {
        p_bus->last_rx_timestamp_ms = now_ms;
    }
    p_bus->last_dma_cursor = current_cursor;

    size_t head       = p_bus->rx_head;
    const size_t tail = p_bus->rx_tail;
    uartBusAcquireBarrier();
    size_t pushed     = 0U;

    for (uint16_t i = 0U; i < new_bytes; ++i)
    {
        const size_t next = uartBusRingNext(head);
        if (next == tail)
        {
            break; /* 环形流已满 */
        }
        const uint16_t src_idx      = (uint16_t)((last_pos + i) % PLAT_UART_BUS_RX_DMA_BUF_SIZE);
        p_bus->rx_ring_storage[head] = p_bus->dma_rx_buf[src_idx];
        head                         = next;
        pushed++;
    }
    uartBusReleaseBarrier();
    p_bus->rx_head = head;

    if (pushed < (size_t)new_bytes)
    {
        p_bus->stats.rx_overflow_dropped += (uint32_t)((size_t)new_bytes - pushed);
    }

    if ((p_bus->rx_notify_cb != NULL) && (pushed > 0U))
    {
        p_bus->rx_notify_cb(p_bus->rx_cb_ctx, pushed);
    }
}
