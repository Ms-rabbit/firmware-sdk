/*!
    \file       usb_hid_bus.h
    \brief      通用无 OS 依赖 USB CustomHID 逻辑总线中间件 (C11 / C++17 通用)
    \details    1. 100% 纯 C11，零 STM32/FreeRTOS 依赖，统一返回 Status_t；
                2. 支持调用方注入任意报文尺寸（如 FS 64B / HS 512B）与静态环形槽位缓冲，
                   同一工程可共存多种尺寸实例且零堆分配；
                3. SPSC 环形游标与状态统计采用 Acquire/Release 原子内存屏障，保障 Cortex-M4/M7/M33
                   ISR 写 / 任务读并发安全。
*/
#ifndef PLAT_BUS_USB_HID_BUS_H
#define PLAT_BUS_USB_HID_BUS_H

#include "plat/base/status.h"
#include "plat/bus/usb_hid_bus_hw.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*! \brief 单个接收环形槽位的长度与时间戳元数据 */
typedef struct {
    uint16_t len;
    uint32_t timestamp_ms;
} UsbHidBus_SlotMeta_t;

/*! \brief USB CustomHID 总线运行时统计（全部按原子计数器维护） */
typedef struct {
    uint32_t tx_reports_total;
    uint32_t tx_bytes_total;
    uint32_t tx_busy_rejected;
    uint32_t tx_hw_errors;
    uint32_t rx_reports_total;
    uint32_t rx_bytes_total;
    uint32_t rx_overflow_dropped;
} UsbHidBus_Stats_t;

/*! \brief USB OUT 中断到达后的可选轻量通知回调（勿在回调内执行阻塞操作） */
typedef void (*UsbHidBus_RxNotifyCallback_t)(void *user_ctx, const uint8_t *report, uint16_t len,
                                             uint32_t timestamp_ms);

/*! \brief USB CustomHID 总线初始化配置（由调用方注入静态存储区，支持 FS 64B / HS 512B 共存） */
typedef struct {
    const UsbHidHwOps_t *hw_ops; /*!< 底层 USB HID 硬件操作表 (必填) */
    void *hw_ctx; /*!< 透传给 hw_ops 的实例上下文 (可为 NULL) */
    uint16_t report_size; /*!< 单包最大字节数 (>0，例如 FS 为 64，HS 为 512) */
    uint8_t
        *rx_storage_buf; /*!< 调用方提供的静态接收载荷区 (长度 >= rx_slot_count * report_size) */
    UsbHidBus_SlotMeta_t *rx_meta_buf; /*!< 调用方提供的静态元数据数组 (元素数 >= rx_slot_count) */
    size_t rx_slot_count; /*!< 环形槽位总数 (>= 2，可用队列深度为 rx_slot_count - 1) */
} UsbHidBus_Config_t;

typedef struct {
    UsbHidBus_Config_t config;

    /* SPSC 接收环形队列游标（在 .c 中通过 Acquire/Release 原子操作访问） */
    size_t rx_head;
    size_t rx_tail;

    UsbHidBus_RxNotifyCallback_t rx_notify_cb;
    void *rx_cb_ctx;

    UsbHidBus_Stats_t stats;
    uint32_t is_initialized;
    uint32_t is_started;
} UsbHidBus_t;

Status_t UsbHidBus_Init(UsbHidBus_t *p_bus, const UsbHidBus_Config_t *p_cfg);
Status_t UsbHidBus_Start(UsbHidBus_t *p_bus);
Status_t UsbHidBus_Stop(UsbHidBus_t *p_bus);

bool UsbHidBus_IsInitialized(const UsbHidBus_t *p_bus);
bool UsbHidBus_IsReady(const UsbHidBus_t *p_bus);

Status_t UsbHidBus_Transmit(UsbHidBus_t *p_bus, const uint8_t *p_data, uint16_t len);
bool UsbHidBus_Receive(UsbHidBus_t *p_bus, uint8_t *p_out_data, uint16_t max_len,
                       uint16_t *p_out_len, uint32_t *p_out_timestamp_ms);
size_t UsbHidBus_GetRxPendingCount(const UsbHidBus_t *p_bus);
void UsbHidBus_FlushRx(UsbHidBus_t *p_bus);

void UsbHidBus_BindRxNotify(UsbHidBus_t *p_bus, UsbHidBus_RxNotifyCallback_t cb, void *user_ctx);

void UsbHidBus_GetStats(const UsbHidBus_t *p_bus, UsbHidBus_Stats_t *p_out_stats);
void UsbHidBus_ResetStats(UsbHidBus_t *p_bus);

/* 板级 USB OUT 中断注入入口 */
void UsbHidBus_OnRxReport_ISR(UsbHidBus_t *p_bus, const uint8_t *p_report, uint16_t len,
                              uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* PLAT_BUS_USB_HID_BUS_H */
