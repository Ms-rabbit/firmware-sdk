/*!
    \file       strain_hw.h
    \brief      电桥应变片传感器底层 ADC/DAC 硬件操作表契约 (纯 C11 / C++17 通用)
    \details    1. 采用常量函数指针表 (StrainHwOps_t) + 实例上下文 (void *ctx)，零全局单例假设；
                2. 零芯片寄存器头文件、零 RTOS 强依赖；
                3. 支持单板多路独立电桥实例与 PC 零全局状态单测。
*/
#ifndef SDK_STRAIN_STRAIN_HW_H
#define SDK_STRAIN_STRAIN_HW_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*! \brief 应变片电桥底层硬件操作函数表（推荐定义为 const 驻留 Flash .rodata） */
typedef struct {
    /*! \brief 初始化电桥相关外设 (ADC / DAC / 分时定时器，可选，NULL 表示已提前初始化) */
    bool (*init)(void *ctx);

    /*! \brief 读取指定通道最新原始 12 位 ADC 读数 (0..4095 LSB) */
    bool (*get_raw_adc)(void *ctx, uint8_t channel, uint16_t *p_raw_adc_lsb);

    /*! \brief 设置指定通道的电桥调零偏置 DAC 输出 (0..4095 LSB) */
    bool (*set_dac_bias)(void *ctx, uint8_t channel, uint16_t dac_bias_lsb);

    /*! \brief 毫秒级建立延时 (用于二分调零电桥 RC 建立等待，解耦裸机与 RTOS) */
    void (*delay_ms)(void *ctx, uint32_t ms);
} StrainHwOps_t;

/*! \brief 校验应变片硬件操作表必填回调是否完备 */
static inline bool StrainHw_IsValid(const StrainHwOps_t *ops)
{
    return (ops != NULL) &&
           (ops->get_raw_adc != NULL) &&
           (ops->set_dac_bias != NULL) &&
           (ops->delay_ms != NULL);
}

#ifdef __cplusplus
}
#endif

#endif /* SDK_STRAIN_STRAIN_HW_H */
