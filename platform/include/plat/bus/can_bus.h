/*!
    \file       can_bus.h
    \brief      通用极简 CAN / CAN-FD 链路看护与收发状态机 (纯 C11 / C++17 通用)
    \details    1. 100% 纯 C11，零 RTOS 依赖，Bootloader 与 App 均直接可用；
                2. 仅负责通用物理链路职责：Bus-Off 边沿自愈、两阶段发送超时防死锁、远程帧过滤与链路统计；
                3. 通过 CanHwOps_t 常量函数指针表 + void *ctx 与芯片外设完全解耦。
*/
#ifndef PLAT_BUS_CAN_BUS_H
#define PLAT_BUS_CAN_BUS_H

#include "plat/bus/can_bus_hw.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef PLAT_CAN_BUS_DEFAULT_TX_TIMEOUT_MS
#define PLAT_CAN_BUS_DEFAULT_TX_TIMEOUT_MS (100U) /*!< 默认发送超时时间 (ms) */
#endif

#ifndef PLAT_CAN_BUS_HARD_CLEAR_GRACE_MS
#define PLAT_CAN_BUS_HARD_CLEAR_GRACE_MS   (100U) /*!< 软 Abort 后等待硬件响应的防死锁宽限时间 (ms) */
#endif

typedef enum {
    CAN_BUS_EDGE_NONE = 0,
    CAN_BUS_EDGE_ENTERED_BUS_OFF,
    CAN_BUS_EDGE_RECOVERED
} CanBus_Edge_t;

typedef enum {
    CAN_BUS_TX_EVENT_NONE = 0,
    CAN_BUS_TX_EVENT_SENT,
    CAN_BUS_TX_EVENT_FAILED
} CanBus_TxEvent_t;

typedef enum {
    CAN_BUS_TX_STATE_IDLE = 0,
    CAN_BUS_TX_STATE_BUSY,
    CAN_BUS_TX_STATE_ABORTING
} CanBus_TxState_t;

typedef struct {
    CanBus_Edge_t    bus;
    CanBus_TxEvent_t tx;
} CanBus_StepResult_t;

typedef struct {
    uint32_t clock_hz;
    uint32_t rx_overrun_count;
    uint32_t rx_remote_count;
    uint32_t tx_submit_count;
    uint32_t tx_complete_count;
    uint32_t tx_timeout_count;
    uint32_t error_status;
    uint32_t error_counter;
    bool     init_ok;
} CanBus_Stats_t;

typedef struct {
    const CanHwOps_t *hw_ops; /*!< 底层 CAN 硬件操作表 (必填) */
    void             *hw_ctx; /*!< 透传给 hw_ops 的实例上下文 (可为 NULL) */
} CanBus_Config_t;

typedef struct {
    CanBus_Config_t  config;
    uint32_t         tx_start_ms;
    uint16_t         tx_timeout_ms;
    CanBus_TxState_t tx_state;
    bool             bus_off;
    CanBus_Stats_t   stats;
} CanBus_t;

bool                CanBus_Init(CanBus_t *p_bus, const CanBus_Config_t *p_cfg);
CanBus_StepResult_t CanBus_Step(CanBus_t *p_bus, uint32_t now_ms);

bool                CanBus_PollRx(CanBus_t *p_bus, CanBusFrame_t *p_out_frame);
bool                CanBus_SubmitTx(CanBus_t            *p_bus,
                                    const CanBusFrame_t *p_frame,
                                    uint32_t             now_ms,
                                    uint16_t             timeout_ms);
void                CanBus_AbortTx(CanBus_t *p_bus);

bool                CanBus_IsTxBusy(const CanBus_t *p_bus);
void                CanBus_GetStats(const CanBus_t *p_bus, CanBus_Stats_t *p_out_stats);

#ifdef __cplusplus
}
#endif

#endif /* PLAT_BUS_CAN_BUS_H */
