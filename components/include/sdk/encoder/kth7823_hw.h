/*!
    \file       kth7823_hw.h
    \brief      KTH7823 16-bit SPI 磁编码器底层硬件操作表契约 (纯 C11 / C++17 通用)
    \details    1. 采用常量函数指针表 (Kth7823HwOps_t) + 实例上下文 (void *ctx)，零全局单例假设；
                2. 零芯片寄存器头文件、零 RTOS 强依赖，支持单板多颗 KTH7823 独立实例化；
                3. 支持 SPI 总线复用的板卡通过 transfer_u16 内部完成片选与总线模式切换。
*/
#ifndef SDK_ENCODER_KTH7823_HW_H
#define SDK_ENCODER_KTH7823_HW_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*! \brief KTH7823 底层 SPI 硬件操作函数表（推荐定义为 const 驻留 Flash .rodata） */
typedef struct {
    /*! \brief 初始化 SPI 外设与片选引脚 (可选，NULL 表示已由板级提前初始化) */
    bool (*init)(void *ctx);

    /*! \brief 阻塞式 SPI 16 位全双工收发（含完整片选拉低->传输->拉高事务） */
    bool (*transfer_u16)(void *ctx, uint16_t tx_val, uint16_t *p_rx_val);
} Kth7823HwOps_t;

/*! \brief 校验 KTH7823 硬件操作表必填回调是否完备 */
static inline bool Kth7823Hw_IsValid(const Kth7823HwOps_t *ops)
{
    return (ops != NULL) && (ops->transfer_u16 != NULL);
}

#ifdef __cplusplus
}
#endif

#endif /* SDK_ENCODER_KTH7823_HW_H */
