/*!
    \file       can_bus_hw.h
    \brief      CAN / CAN-FD 物理控制器硬件抽象操作表契约 (C11 / C++17 通用)
    \details    1. 纯物理帧 (CanBusFrame_t) + 常量函数指针表 (CanHwOps_t) + 实例上下文 (void *ctx)；
                2. 零芯片寄存器头文件、零上层协议概念；
                3. 支持单 MCU 多路 CAN 实例化与 PC 零全局状态单测。
*/
#ifndef PLAT_BUS_CAN_BUS_HW_H
#define PLAT_BUS_CAN_BUS_HW_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PLAT_CAN_BUS_MAX_DATA 64U

/*! \brief 协议无关的原始 CAN / CAN-FD 物理帧 */
typedef struct {
    uint32_t id;
    uint8_t  dlc;
    uint8_t  len;
    uint8_t  ext;
    uint8_t  fdf;
    uint8_t  brs;
    uint8_t  data[PLAT_CAN_BUS_MAX_DATA];
} CanBusFrame_t;

/*! \brief 底层 CAN 硬件操作函数表（推荐定义为 const 驻留 Flash .rodata） */
typedef struct {
    uint32_t (*get_clock_hz)(void *ctx);
    void     (*arm_rx)(void *ctx);
    bool     (*poll_rx)(void *ctx, CanBusFrame_t *out_frame, bool *out_overrun, bool *out_remote);
    void     (*submit_tx)(void *ctx, const CanBusFrame_t *frame);
    bool     (*is_tx_complete)(void *ctx, bool *out_aborted);
    void     (*clear_tx_inactive)(void *ctx);
    void     (*abort_tx)(void *ctx);
    bool     (*is_bus_off)(void *ctx);
    void     (*get_error_regs)(void *ctx, uint32_t *out_err_stat, uint32_t *out_err_cnt);
} CanHwOps_t;

/*! \brief 校验 CAN 硬件操作表必填回调是否完备 */
static inline bool CanHw_IsValid(const CanHwOps_t *ops)
{
    return (ops != NULL) &&
           (ops->get_clock_hz != NULL) &&
           (ops->arm_rx != NULL) &&
           (ops->poll_rx != NULL) &&
           (ops->submit_tx != NULL) &&
           (ops->is_tx_complete != NULL) &&
           (ops->clear_tx_inactive != NULL) &&
           (ops->abort_tx != NULL) &&
           (ops->is_bus_off != NULL) &&
           (ops->get_error_regs != NULL);
}

#ifdef __cplusplus
}
#endif

#endif /* PLAT_BUS_CAN_BUS_HW_H */
