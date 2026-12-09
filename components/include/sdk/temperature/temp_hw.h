/*!
    \file       temp_hw.h
    \brief      NTC/ADC 温度传感器底层硬件操作表契约 (纯 C11 / C++17 通用)
    \details    1. 采用常量函数指针表 (TempHwOps_t) + 实例上下文 (void *ctx)，零全局单例；
                2. 零芯片寄存器头文件、零 RTOS 强依赖，支持单板多路电机/板载温度传感器独立实例化。
*/
#ifndef SDK_TEMPERATURE_TEMP_HW_H
#define SDK_TEMPERATURE_TEMP_HW_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*! \brief 温度传感器底层 ADC 硬件操作函数表（推荐定义为 const 驻留 Flash .rodata） */
typedef struct {
    /*! \brief 初始化 ADC 通道 (可选，NULL 表示已提前初始化) */
    bool (*init)(void *ctx);

    /*! \brief 读取原始 12 位 ADC 值 (0..4095) */
    bool (*read_raw_adc)(void *ctx, uint16_t *p_raw_adc);
} TempHwOps_t;

/*! \brief 校验温度传感器硬件操作表必填回调是否完备 */
static inline bool TempHw_IsValid(const TempHwOps_t *ops)
{
    return (ops != NULL) && (ops->read_raw_adc != NULL);
}

#ifdef __cplusplus
}
#endif

#endif /* SDK_TEMPERATURE_TEMP_HW_H */
