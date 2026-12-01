/*!
    \file       eskin_hw.h
    \brief      行列扫描式电子皮肤（压力矩阵）底层硬件操作表契约 (纯 C11 / C++17 通用)
    \details    1. 采用常量函数指针表 (ESkinHwOps_t) + 实例上下文 (void *ctx)，零全局单例、零芯片头文件；
                2. SDK 内部仅处理规范的逻辑坐标 row (0..rows-1) 与 col (0..cols-1)；
                   各板卡 PCB 的 MUX 跳线映射表（如 {2, 1, 0, 3, 4, 6}）与引脚操作全部收口在板级 BSP 回调内；
                3. ADC 硬件中断向量（如 ADC3_IRQHandler）保留在板级 BSP，中断中读取 ADC 值后调用
                   ESkinMatrixBase::onSampleISR(raw_adc, now_ms) 即可完成滤波、翻页与下一节点选通。
*/
#ifndef SDK_TACTILE_ESKIN_HW_H
#define SDK_TACTILE_ESKIN_HW_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*! \brief 电子皮肤行列扫描硬件操作函数表（推荐定义为 const 驻留 Flash .rodata） */
typedef struct {
    /*! \brief 可选硬件初始化（NULL 表示已由板级 BSP 提前完成 GPIO / TIM / ADC 初始化） */
    bool (*init)(void *ctx);

    /*! \brief 选通逻辑行 row (0..rows-1)，由板级实现映射到具体 MUX 地址线 */
    void (*select_row)(void *ctx, uint8_t row);

    /*! \brief 选通逻辑列 col (0..cols-1) 并释放其余列为高阻态 */
    void (*select_col)(void *ctx, uint8_t col);

    /*! \brief 可选：释放全部行列选通（复位/停止时调用，NULL 表示忽略） */
    void (*release_all)(void *ctx);
} ESkinHwOps_t;

/*! \brief 校验电子皮肤硬件操作表必填回调是否完备 */
static inline bool ESkinHw_IsValid(const ESkinHwOps_t *ops)
{
    return (ops != NULL) && (ops->select_row != NULL) && (ops->select_col != NULL);
}

#ifdef __cplusplus
}
#endif

#endif /* SDK_TACTILE_ESKIN_HW_H */
