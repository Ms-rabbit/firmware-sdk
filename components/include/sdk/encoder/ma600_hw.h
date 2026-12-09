/*!
    \file       ma600_hw.h
    \brief      MPS MA600 磁编码器底层 SPI 硬件操作表契约 (纯 C11 / C++17 通用)
    \details    1. 采用常量函数指针表 (Ma600HwOps_t) + 实例上下文 (void *ctx)，零全局单例假设；
                2. 单块板卡可为多颗 MA600 分别传入各自的 ctx (如 SPI/CSN 句柄) 独立实例化；
                3. 支持阻塞单帧 (transfer_u16 必填) 与非阻塞 DMA 流水线 (start_dma_transfer 可选)。
*/
#ifndef SDK_ENCODER_MA600_HW_H
#define SDK_ENCODER_MA600_HW_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*! \brief MA600 底层 SPI 硬件操作函数表（推荐定义为 const 驻留 Flash .rodata） */
typedef struct {
    /*! \brief 初始化 SPI 外设与片选引脚 (可选，NULL 表示已由板级提前初始化) */
    bool (*init)(void *ctx);

    /*! \brief 控制片选引脚 CSN (true: 拉高释放总线, false: 拉低选中芯片) */
    void (*set_cs)(void *ctx, bool is_high);

    /*! \brief 微秒级硬件延时 (用于满足 tIdleReg >= 120ns 与 tRestore = 240us 等时序) */
    void (*delay_us)(void *ctx, uint32_t us);

    /*! \brief 阻塞式 SPI 16 位全双工收发 (含完整 CS 拉低->传输->拉高事务；p_rx_val 允许为 NULL 表示丢弃回读字) */
    bool (*transfer_u16)(void *ctx, uint16_t tx_val, uint16_t *p_rx_val);

    /*! \brief 启动非阻塞 SPI DMA 双向收发 (可选，NULL 表示仅使用阻塞模式) */
    bool (*start_dma_transfer)(void *ctx, const uint16_t *p_tx_buf, uint16_t *p_rx_buf,
                               uint16_t count);

    /*! \brief 查询 SPI DMA 是否仍在搬运 (可选，NULL 表示空闲) */
    bool (*is_dma_busy)(void *ctx);
} Ma600HwOps_t;

/*! \brief 校验 MA600 硬件操作表必填回调是否完备 */
static inline bool Ma600Hw_IsValid(const Ma600HwOps_t *ops) {
    return (ops != NULL) && (ops->set_cs != NULL) && (ops->delay_us != NULL) &&
           (ops->transfer_u16 != NULL);
}

#ifdef __cplusplus
}
#endif

#endif /* SDK_ENCODER_MA600_HW_H */
