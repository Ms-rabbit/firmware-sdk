/*!
    \file       uart_bus.h
    \brief      通用无 OS 依赖 UART DMA 逻辑总线中间件 (C11 / C++17 通用)
    \details    1. 100% 纯 C11，零 FreeRTOS 强依赖，裸机与 RTOS 均直接可用；
                2. 内置零堆静态单写单读 (ISR 写 / 任务读) 接收环形流与非阻塞 DMA 链式发送状态机；
                3. 若 RTOS 场景需要数据到达唤醒阻塞任务，可注册 rx_notify_cb 在板级回调中触发任务通知。
*/
#ifndef PLAT_BUS_UART_BUS_H
#define PLAT_BUS_UART_BUS_H

#include "plat/bus/uart_bus_hw.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef PLAT_UART_BUS_TX_BUF_SIZE
#define PLAT_UART_BUS_TX_BUF_SIZE        (32U)  /*!< 静态 DMA 发送活动缓冲区 (字节) */
#endif

#ifndef PLAT_UART_BUS_RX_DMA_BUF_SIZE
#define PLAT_UART_BUS_RX_DMA_BUF_SIZE    (256U) /*!< 硬件 DMA 循环接收缓冲区 (字节) */
#endif

#ifndef PLAT_UART_BUS_RX_STREAM_BUF_SIZE
#define PLAT_UART_BUS_RX_STREAM_BUF_SIZE (256U) /*!< 软件接收环形流可用容量 (字节) */
#endif

typedef enum {
    UART_BUS_OK = 0,
    UART_BUS_ERR_BUSY,
    UART_BUS_ERR_PARAM,
    UART_BUS_ERR_HARDWARE
} UartBus_Result_t;

typedef enum {
    UART_BUS_TX_STATE_IDLE = 0,
    UART_BUS_TX_STATE_DMA_BUSY,
    UART_BUS_TX_STATE_WIRE_SHIFTING
} UartBus_TxState_t;

typedef enum {
    UART_BUS_RX_STATE_EMPTY = 0,
    UART_BUS_RX_STATE_HAVE_DATA,
    UART_BUS_RX_STATE_FULL
} UartBus_RxState_t;

typedef struct {
    UartBus_TxState_t tx_state;
    UartBus_RxState_t rx_state;
} UartBus_Status_t;

typedef struct {
    uint32_t tx_bytes_total;
    uint32_t rx_bytes_total;
    uint32_t tx_busy_rejected;
    uint32_t rx_overflow_dropped;
    uint32_t rx_idle_events;
} UartBus_Stats_t;

typedef void (*UartBus_TxCpltCallback_t)(void *user_ctx);
typedef void (*UartBus_RxNotifyCallback_t)(void *user_ctx, size_t new_bytes);

typedef struct {
    const UartHwOps_t *hw_ops;           /*!< 底层 UART DMA 硬件操作表 (必填) */
    void              *hw_ctx;           /*!< 透传给 hw_ops 的实例上下文 (可为 NULL) */
    uint32_t           baud_rate;        /*!< 记录用波特率 */
    bool               enable_timestamp; /*!< 是否记录最新空闲帧物理到达时间戳 */
} UartBus_Config_t;

typedef struct {
    UartBus_Config_t           config;

    /* 静态接收环形字节流 (ISR 单写 rx_head，任务单读 rx_tail) */
    uint8_t                    rx_ring_storage[PLAT_UART_BUS_RX_STREAM_BUF_SIZE + 1U];
    volatile size_t            rx_head;
    volatile size_t            rx_tail;

    /* 发送状态机与静态 DMA 缓冲 */
    uint8_t                    dma_tx_buf[PLAT_UART_BUS_TX_BUF_SIZE];
    uint16_t                   last_tx_len;
    volatile UartBus_TxState_t tx_state;
    UartBus_TxCpltCallback_t   tx_cplt_cb;
    void                      *tx_cb_ctx;

    /* 硬件 DMA 循环接收区 */
    uint8_t                    dma_rx_buf[PLAT_UART_BUS_RX_DMA_BUF_SIZE];
    volatile uint32_t          last_rx_timestamp_ms;
    uint16_t                   last_dma_cursor;
    UartBus_RxNotifyCallback_t rx_notify_cb;
    void                      *rx_cb_ctx;

    UartBus_Stats_t            stats;
    bool                       is_initialized;
    bool                       is_started;
} UartBus_t;

UartBus_Result_t  UartBus_Init(UartBus_t *p_bus, const UartBus_Config_t *p_cfg);
UartBus_Result_t  UartBus_Start(UartBus_t *p_bus);
UartBus_Result_t  UartBus_Stop(UartBus_t *p_bus);

bool              UartBus_IsInitialized(const UartBus_t *p_bus);
bool              UartBus_IsReady(const UartBus_t *p_bus);

UartBus_Result_t  UartBus_TransmitAsync(UartBus_t *p_bus, const uint8_t *p_data, size_t len);
bool              UartBus_IsTxIdle(const UartBus_t *p_bus);
UartBus_TxState_t UartBus_GetTxState(const UartBus_t *p_bus);
UartBus_RxState_t UartBus_GetRxState(const UartBus_t *p_bus);
UartBus_Status_t  UartBus_GetStatus(const UartBus_t *p_bus);
bool              UartBus_IsWireTxComplete(const UartBus_t *p_bus);

size_t            UartBus_ReadStream(UartBus_t *p_bus, uint8_t *p_dest, size_t max_len);
size_t            UartBus_ReadStreamTimed(UartBus_t *p_bus,
                                          uint8_t *p_dest,
                                          uint32_t *p_rx_timestamp_ms,
                                          size_t max_len);
void              UartBus_FlushRx(UartBus_t *p_bus);

void              UartBus_RegisterTxCallback(UartBus_t *p_bus, UartBus_TxCpltCallback_t cb, void *user_ctx);
void              UartBus_RegisterRxNotifyCallback(UartBus_t *p_bus, UartBus_RxNotifyCallback_t cb, void *user_ctx);

void              UartBus_GetStats(const UartBus_t *p_bus, UartBus_Stats_t *p_out_stats);
void              UartBus_ResetStats(UartBus_t *p_bus);

/* 板级中断注入入口 */
void              UartBus_OnTxComplete_ISR(UartBus_t *p_bus);
void              UartBus_OnRxIdle_ISR(UartBus_t *p_bus, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* PLAT_BUS_UART_BUS_H */
