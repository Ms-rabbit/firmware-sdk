/*!
    \file       storage_hw.h
    \brief      非易失存储底层硬件操作表契约 (C11 / C++17 通用)
    \details    1. 纯 C11 语义，零芯片寄存器、零 BSP 头文件、零 RTOS 强依赖；
                2. 通过函数指针表 StorageHwOps_t + 实例上下文 void *ctx 注入物理驱动，
                   支持单板多存储介质（片内 Flash / 外置 QSPI Flash / EEPROM）与 PC 零全局状态单测；
                3. begin_read/end_read/begin_write/end_write 会话钩子为可选，无需缓存/锁控制的后端可置 NULL。
*/
#ifndef PLAT_STORAGE_STORAGE_HW_H
#define PLAT_STORAGE_STORAGE_HW_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*! \brief 底层 Flash / 非易失存储硬件操作函数表（推荐定义为 const 驻留 Flash .rodata） */
typedef struct {
    /*! \brief 可选：开启只读会话（如失能 Flash Cache 确保读到底层物理数据），可为 NULL */
    void (*begin_read)(void *ctx);
    /*! \brief 可选：结束只读会话（如恢复 Cache 状态），可为 NULL */
    void (*end_read)(void *ctx);
    /*! \brief 可选：开启独占写会话（关中断 + 失能 Cache + FMC 解锁），可为 NULL */
    void (*begin_write)(void *ctx);
    /*! \brief 可选：结束独占写会话（FMC 上锁 + 内存屏障 + 恢复 Cache 与中断），可为 NULL */
    void (*end_write)(void *ctx);

    /*! \brief 必填：从指定物理地址读取 len 字节至 dst（成功返回 0，失败返回非 0） */
    int (*read)(void *ctx, uint32_t addr, void *dst, uint32_t len);
    /*! \brief 必填：向 8 字节对齐地址编程 64-bit 双字（成功返回 0，失败返回非 0） */
    int (*program8)(void *ctx, uint32_t addr, uint64_t value);
    /*! \brief 必填：擦除 addr 对应的整个存储块/扇区（成功返回 0，失败返回非 0） */
    int (*erase_block)(void *ctx, uint32_t addr);
} StorageHwOps_t;

/*! \brief 校验硬件操作表必填回调是否完备 */
static inline bool StorageHw_IsValid(const StorageHwOps_t *ops)
{
    return (ops != NULL) &&
           (ops->read != NULL) &&
           (ops->program8 != NULL) &&
           (ops->erase_block != NULL);
}

/*! \brief 检查缓冲区是否全部处于未编程擦除态 (0xFF) */
static inline bool Storage_IsBlank(const uint8_t *data, size_t length)
{
    if (data == NULL)
    {
        return (length == 0U);
    }
    for (size_t i = 0U; i < length; ++i)
    {
        if (data[i] != 0xFFU)
        {
            return false;
        }
    }
    return true;
}

#ifdef __cplusplus
}
#endif

#endif /* PLAT_STORAGE_STORAGE_HW_H */
