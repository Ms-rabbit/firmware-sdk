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

/*!
    \brief  初始化 USB CustomHID 逻辑总线实例（零堆，绑定调用方静态缓冲）
    \param  p_bus 总线实例指针
    \param  p_cfg 初始化配置（含硬件操作表、单包尺寸与静态接收环形区）
    \return STATUS_OK 成功；STATUS_ERR_PARAM 参数非法或缓冲配置无效
*/
Status_t UsbHidBus_Init(UsbHidBus_t *p_bus, const UsbHidBus_Config_t *p_cfg);

/*!
    \brief  启动总线（先暂停 ISR、清空接收队列，再以 Release 屏障开放收发）
    \param  p_bus 总线实例指针
    \return STATUS_OK 成功；STATUS_ERR_PARAM 实例未初始化
*/
Status_t UsbHidBus_Start(UsbHidBus_t *p_bus);

/*!
    \brief  停止总线（阻断后续发送并忽略新的 ISR 接收报文）
    \param  p_bus 总线实例指针
    \return STATUS_OK 成功；STATUS_ERR_PARAM 实例未初始化
*/
Status_t UsbHidBus_Stop(UsbHidBus_t *p_bus);

/*! \brief 查询总线实例是否已完成初始化 */
bool UsbHidBus_IsInitialized(const UsbHidBus_t *p_bus);

/*! \brief 查询总线实例是否已初始化且处于运行就绪态 */
bool UsbHidBus_IsReady(const UsbHidBus_t *p_bus);

/*!
    \brief  向主机发送一包 HID Report（非阻塞）
    \param  p_bus  总线实例指针
    \param  p_data 待发送数据指针
    \param  len    发送字节数（1..report_size）
    \return STATUS_OK 成功；STATUS_ERR_BUSY 端点忙；STATUS_ERR_HARDWARE 底层发送失败；STATUS_ERR_PARAM 参数/状态非法
*/
Status_t UsbHidBus_Transmit(UsbHidBus_t *p_bus, const uint8_t *p_data, uint16_t len);

/*!
    \brief  从 SPSC 接收环形队列弹出一包 HID Report（任务上下文调用）
    \param  p_bus              总线实例指针
    \param  p_out_data         输出载荷缓冲
    \param  max_len            输出缓冲最大字节数
    \param  p_out_len          可选，返回实际拷贝字节数
    \param  p_out_timestamp_ms 可选，返回报文到达时的毫秒时间戳
    \return true 成功读出一包；false 队列为空或参数非法
*/
bool UsbHidBus_Receive(UsbHidBus_t *p_bus, uint8_t *p_out_data, uint16_t max_len,
                       uint16_t *p_out_len, uint32_t *p_out_timestamp_ms);

/*! \brief 查询接收环形队列中当前待读取的报文包数 */
size_t UsbHidBus_GetRxPendingCount(const UsbHidBus_t *p_bus);

/*! \brief 清空接收环形队列中的全部未读报文（消费者侧调用） */
void UsbHidBus_FlushRx(UsbHidBus_t *p_bus);

/*!
    \brief  绑定 USB OUT 报文到达时的可选轻量通知回调（传 NULL 解绑）
    \param  p_bus    总线实例指针
    \param  cb       中断上下文回调函数指针
    \param  user_ctx 透传给回调的用户上下文
*/
void UsbHidBus_BindRxNotify(UsbHidBus_t *p_bus, UsbHidBus_RxNotifyCallback_t cb, void *user_ctx);

/*! \brief 读取总线原子统计快照（收发包数、字节数、忙拒发与溢出丢包） */
void UsbHidBus_GetStats(const UsbHidBus_t *p_bus, UsbHidBus_Stats_t *p_out_stats);

/*! \brief 将总线原子统计计数器全部清零（并发安全，无 memset 竞态） */
void UsbHidBus_ResetStats(UsbHidBus_t *p_bus);

/*!
    \brief  板级 USB OUT 中断注入入口：将收到的 HID 报文入队并触发可选通知回调
    \param  p_bus    总线实例指针
    \param  p_report 底层收到的原始报文指针
    \param  len      报文长度（超过 report_size 时自动安全截断）
    \param  now_ms   当前系统毫秒时间戳
*/
void UsbHidBus_OnRxReport_ISR(UsbHidBus_t *p_bus, const uint8_t *p_report, uint16_t len,
                              uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* PLAT_BUS_USB_HID_BUS_H */
