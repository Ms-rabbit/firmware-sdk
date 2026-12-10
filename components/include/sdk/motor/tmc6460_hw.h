/*!
    \file       tmc6460_hw.h
    \brief      ADI/Trinamic TMC6460 BLDC FOC 驱动芯片 SPI 硬件操作表契约 (纯 C11 / C++17 通用)
    \details    1. 采用常量函数指针表 (Tmc6460HwOps_t) + 实例上下文 (void *ctx)，零全局单例；
                2. TMC6460 SPI 报文固定 6 字节全双工收发，由板卡 BSP 在 spi_transfer 中管理片选与模式切换；
                3. 零芯片寄存器头文件、零 RTOS 依赖，支持多颗 TMC6460 独立实例化与 PC 宿主机单测。
*/
#ifndef SDK_MOTOR_TMC6460_HW_H
#define SDK_MOTOR_TMC6460_HW_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*! \brief TMC6460 底层硬件操作函数表（推荐定义为 const 驻留 Flash .rodata） */
typedef struct {
    /*! \brief 初始化 SPI/使能引脚等硬件外设 (可选，NULL 表示已提前初始化) */
    bool (*init)(void *ctx);

    /*! \brief 执行一次 6 字节 TMC6460 SPI 报文全双工收发（tx_rx 原地覆盖为回读字节） */
    bool (*spi_transfer)(void *ctx, uint8_t *tx_rx_buf, size_t len);

    /*! \brief 硬件使能/关断功率级 (可选，NULL 表示仅通过寄存器使能) */
    void (*set_enable_pin)(void *ctx, bool enable);

    /*! \brief 毫秒级延时 (可选，用于初始化建立等待) */
    void (*delay_ms)(void *ctx, uint32_t ms);
} Tmc6460HwOps_t;

/*! \brief 校验 TMC6460 硬件操作表必填回调是否完备 */
static inline bool Tmc6460Hw_IsValid(const Tmc6460HwOps_t *ops) {
    return (ops != NULL) && (ops->spi_transfer != NULL);
}

#ifdef __cplusplus
}
#endif

#endif /* SDK_MOTOR_TMC6460_HW_H */
