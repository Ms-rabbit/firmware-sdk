/*!
    \file       usb_hid_bus_hw.h
    \brief      USB CustomHID 底层硬件操作表契约 (C11 / C++17 通用)
    \details    1. 纯 C11 语义，零芯片寄存器、零 STM32 USBD、零 RTOS 头文件；
                2. 采用与 CanHwOps_t / UartHwOps_t 一致的操作表 + void *ctx 模式，
                   支持 STM32 USB CustomHID 适配与 PC 零全局状态单元测试。
*/
#ifndef PLAT_BUS_USB_HID_BUS_HW_H
#define PLAT_BUS_USB_HID_BUS_HW_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*! \brief 底层 USB CustomHID 硬件操作函数表（推荐定义为 const 驻留 Flash .rodata） */
typedef struct {
    /*! \brief 发送一包 HID Report（返回 true 表示底层已接收发送请求） */
    bool (*send_report)(void *ctx, const uint8_t *report, uint16_t len);
    /*! \brief 查询发送端点是否空闲可发（可选，为 NULL 时默认认为就绪） */
    bool (*is_tx_ready)(void *ctx);
} UsbHidHwOps_t;

/*! \brief 校验 USB CustomHID 硬件操作表必填回调是否完备 */
static inline bool UsbHidHw_IsValid(const UsbHidHwOps_t *ops) {
    return (ops != NULL) && (ops->send_report != NULL);
}

#ifdef __cplusplus
}
#endif

#endif /* PLAT_BUS_USB_HID_BUS_HW_H */
