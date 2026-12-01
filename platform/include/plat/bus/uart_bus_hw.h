/*!
    \file       uart_bus_hw.h
    \brief      UART DMA 底层硬件操作表契约 (C11 / C++17 通用)
    \details    1. 纯 C11 语义，零芯片寄存器、零 RTOS 头文件；
                2. 采用与 StorageHwOps_t / CanHwOps_t 一致的操作表 + void *ctx 模式，
                   天然支持单 MCU 多串口实例与 PC 零全局状态单测。
*/
#ifndef PLAT_BUS_UART_BUS_HW_H
#define PLAT_BUS_UART_BUS_HW_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*! \brief 底层 UART DMA 硬件操作函数表（推荐定义为 const 驻留 Flash .rodata） */
typedef struct {
    /*! \brief 启动循环 DMA 接收（返回 true 表示成功） */
    bool (*start_rx_dma)(void *ctx, uint8_t *rx_dma_buf, uint16_t rx_buf_size);
    /*! \brief 启动一包数据的异步 DMA 发送（返回 true 表示成功） */
    bool (*start_tx_dma)(void *ctx, const uint8_t *tx_data, uint16_t len);
    /*! \brief 查询物理引脚移位寄存器是否彻底发送完成 (TC 标志) */
    bool (*is_wire_tx_complete)(void *ctx);
    /*! \brief 获取当前 DMA 循环接收写入游标绝对偏移 (0 .. rx_buf_size-1) */
    uint16_t (*get_rx_dma_cursor)(void *ctx);
} UartHwOps_t;

/*! \brief 校验 UART 硬件操作表必填回调是否完备 */
static inline bool UartHw_IsValid(const UartHwOps_t *ops)
{
    return (ops != NULL) &&
           (ops->start_rx_dma != NULL) &&
           (ops->start_tx_dma != NULL) &&
           (ops->is_wire_tx_complete != NULL) &&
           (ops->get_rx_dma_cursor != NULL);
}

#ifdef __cplusplus
}
#endif

#endif /* PLAT_BUS_UART_BUS_HW_H */
