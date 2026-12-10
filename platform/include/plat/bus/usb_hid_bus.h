/*!
    \file       usb_hid_bus.h
    \brief      通用无 OS 依赖 USB CustomHID 逻辑总线中间件 (C11 / C++17 通用)
    \details    1. 100% 纯 C11，零 STM32/FreeRTOS 依赖，裸机与 RTOS 均直接可用；
                2. 内置零堆静态单写单读 (ISR 写 / 任务读) 接收报文环形队列与发送状态统计；
                3. 支持在 ISR 中调用 UsbHidBus_OnRxReport_ISR() 入队并触发可选 rx_notify_cb，
                   彻底解耦底层 USB 驱动与上层业务协议。
*/
#ifndef PLAT_BUS_USB_HID_BUS_H
#define PLAT_BUS_USB_HID_BUS_H

#include "plat/bus/usb_hid_bus_hw.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef PLAT_USB_HID_MAX_REPORT_SIZE
#define PLAT_USB_HID_MAX_REPORT_SIZE (64U) /*!< 单包 HID 报文最大长度 (字节) */
#endif

#ifndef PLAT_USB_HID_RX_QUEUE_DEPTH
#define PLAT_USB_HID_RX_QUEUE_DEPTH (8U) /*!< 静态接收环形队列深度 (报文包数) */
#endif

typedef enum {
    USB_HID_BUS_OK = 0,
    USB_HID_BUS_ERR_PARAM,
    USB_HID_BUS_ERR_BUSY,
    USB_HID_BUS_ERR_HARDWARE,
    USB_HID_BUS_ERR_EMPTY
} UsbHidBus_Result_t;

typedef struct {
    uint8_t data[PLAT_USB_HID_MAX_REPORT_SIZE];
    uint16_t len;
    uint32_t timestamp_ms;
} UsbHidBus_Report_t;

typedef struct {
    uint32_t tx_reports_total;
    uint32_t tx_bytes_total;
    uint32_t tx_busy_rejected;
    uint32_t tx_hw_errors;
    uint32_t rx_reports_total;
    uint32_t rx_bytes_total;
    uint32_t rx_overflow_dropped;
} UsbHidBus_Stats_t;

typedef void (*UsbHidBus_RxNotifyCallback_t)(void *user_ctx, const uint8_t *report, uint16_t len,
                                             uint32_t timestamp_ms);

typedef struct {
    const UsbHidHwOps_t *hw_ops; /*!< 底层 USB HID 硬件操作表 (必填) */
    void *hw_ctx; /*!< 透传给 hw_ops 的实例上下文 (可为 NULL) */
    uint16_t report_size; /*!< 单包最大有效字节数 (0 表示默认 PLAT_USB_HID_MAX_REPORT_SIZE) */
} UsbHidBus_Config_t;

typedef struct {
    UsbHidBus_Config_t config;

    /* 静态接收报文环形队列 (ISR 单写 rx_head，任务单读 rx_tail) */
    UsbHidBus_Report_t rx_ring[PLAT_USB_HID_RX_QUEUE_DEPTH + 1U];
    volatile size_t rx_head;
    volatile size_t rx_tail;

    UsbHidBus_RxNotifyCallback_t rx_notify_cb;
    void *rx_cb_ctx;

    UsbHidBus_Stats_t stats;
    bool is_initialized;
    bool is_started;
} UsbHidBus_t;

UsbHidBus_Result_t UsbHidBus_Init(UsbHidBus_t *p_bus, const UsbHidBus_Config_t *p_cfg);
UsbHidBus_Result_t UsbHidBus_Start(UsbHidBus_t *p_bus);
UsbHidBus_Result_t UsbHidBus_Stop(UsbHidBus_t *p_bus);

bool UsbHidBus_IsInitialized(const UsbHidBus_t *p_bus);
bool UsbHidBus_IsReady(const UsbHidBus_t *p_bus);

UsbHidBus_Result_t UsbHidBus_SendReport(UsbHidBus_t *p_bus, const uint8_t *p_data, uint16_t len);
UsbHidBus_Result_t UsbHidBus_PopRxReport(UsbHidBus_t *p_bus, UsbHidBus_Report_t *p_out_report);
size_t UsbHidBus_GetRxPendingCount(const UsbHidBus_t *p_bus);
void UsbHidBus_FlushRx(UsbHidBus_t *p_bus);

void UsbHidBus_RegisterRxNotifyCallback(UsbHidBus_t *p_bus, UsbHidBus_RxNotifyCallback_t cb,
                                        void *user_ctx);

void UsbHidBus_GetStats(const UsbHidBus_t *p_bus, UsbHidBus_Stats_t *p_out_stats);
void UsbHidBus_ResetStats(UsbHidBus_t *p_bus);

/* 板级 USB OUT 中断注入入口 */
void UsbHidBus_OnRxReport_ISR(UsbHidBus_t *p_bus, const uint8_t *p_report, uint16_t len,
                              uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* PLAT_BUS_USB_HID_BUS_H */
