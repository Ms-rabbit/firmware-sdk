/*!
    \file       byte_order.h
    \brief      对齐安全端序编解码与字节序列化工具 (C11 / C++17 通用)
    \details    1. 纯 C11 语义，零芯片寄存器与 RTOS 依赖，零运行时状态；
                2. 逐字节安全读写，严防 ARM Cortex-M 非对齐访问 HardFault；
                3. 支持小端 (LE) 与大端 (BE) 16/32/64 位无符号/有符号定长整数编解码；
                4. 全 static inline 实现，-O2 下零函数调用开销。
*/
#ifndef PLAT_BASE_BYTE_ORDER_H
#define PLAT_BASE_BYTE_ORDER_H

#define PLAT_BYTE_ORDER_VERSION 1U
#define BYTE_ORDER_VERSION      PLAT_BYTE_ORDER_VERSION

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * 1. 小端模式 (Little-Endian) 读取
 * ========================================================================= */

static inline uint16_t ByteOrder_ReadLE16(const void *p)
{
    const uint8_t *bytes = (const uint8_t *)p;
    return (uint16_t)(((uint16_t)bytes[0]) |
                      (((uint16_t)bytes[1]) << 8U));
}

static inline int16_t ByteOrder_ReadLE16S(const void *p)
{
    return (int16_t)ByteOrder_ReadLE16(p);
}

static inline uint32_t ByteOrder_ReadLE32(const void *p)
{
    const uint8_t *bytes = (const uint8_t *)p;
    return ((uint32_t)bytes[0]) |
           (((uint32_t)bytes[1]) << 8U) |
           (((uint32_t)bytes[2]) << 16U) |
           (((uint32_t)bytes[3]) << 24U);
}

static inline int32_t ByteOrder_ReadLE32S(const void *p)
{
    return (int32_t)ByteOrder_ReadLE32(p);
}

static inline uint64_t ByteOrder_ReadLE64(const void *p)
{
    const uint8_t *bytes = (const uint8_t *)p;
    const uint64_t lo = (uint64_t)ByteOrder_ReadLE32(bytes);
    const uint64_t hi = (uint64_t)ByteOrder_ReadLE32(bytes + 4U);
    return lo | (hi << 32U);
}

static inline int64_t ByteOrder_ReadLE64S(const void *p)
{
    return (int64_t)ByteOrder_ReadLE64(p);
}

/* =========================================================================
 * 2. 小端模式 (Little-Endian) 写入
 * ========================================================================= */

static inline void ByteOrder_WriteLE16(void *p, uint16_t val)
{
    uint8_t *bytes = (uint8_t *)p;
    bytes[0] = (uint8_t)(val & 0xFFU);
    bytes[1] = (uint8_t)((val >> 8U) & 0xFFU);
}

static inline void ByteOrder_WriteLE16S(void *p, int16_t val)
{
    ByteOrder_WriteLE16(p, (uint16_t)val);
}

static inline void ByteOrder_WriteLE32(void *p, uint32_t val)
{
    uint8_t *bytes = (uint8_t *)p;
    bytes[0] = (uint8_t)(val & 0xFFU);
    bytes[1] = (uint8_t)((val >> 8U) & 0xFFU);
    bytes[2] = (uint8_t)((val >> 16U) & 0xFFU);
    bytes[3] = (uint8_t)((val >> 24U) & 0xFFU);
}

static inline void ByteOrder_WriteLE32S(void *p, int32_t val)
{
    ByteOrder_WriteLE32(p, (uint32_t)val);
}

static inline void ByteOrder_WriteLE64(void *p, uint64_t val)
{
    uint8_t *bytes = (uint8_t *)p;
    ByteOrder_WriteLE32(bytes, (uint32_t)(val & 0xFFFFFFFFU));
    ByteOrder_WriteLE32(bytes + 4U, (uint32_t)((val >> 32U) & 0xFFFFFFFFU));
}

static inline void ByteOrder_WriteLE64S(void *p, int64_t val)
{
    ByteOrder_WriteLE64(p, (uint64_t)val);
}

/* =========================================================================
 * 3. 大端模式 (Big-Endian) 读取
 * ========================================================================= */

static inline uint16_t ByteOrder_ReadBE16(const void *p)
{
    const uint8_t *bytes = (const uint8_t *)p;
    return (uint16_t)((((uint16_t)bytes[0]) << 8U) |
                      ((uint16_t)bytes[1]));
}

static inline int16_t ByteOrder_ReadBE16S(const void *p)
{
    return (int16_t)ByteOrder_ReadBE16(p);
}

static inline uint32_t ByteOrder_ReadBE32(const void *p)
{
    const uint8_t *bytes = (const uint8_t *)p;
    return (((uint32_t)bytes[0]) << 24U) |
           (((uint32_t)bytes[1]) << 16U) |
           (((uint32_t)bytes[2]) << 8U) |
           ((uint32_t)bytes[3]);
}

static inline int32_t ByteOrder_ReadBE32S(const void *p)
{
    return (int32_t)ByteOrder_ReadBE32(p);
}

static inline uint64_t ByteOrder_ReadBE64(const void *p)
{
    const uint8_t *bytes = (const uint8_t *)p;
    const uint64_t hi = (uint64_t)ByteOrder_ReadBE32(bytes);
    const uint64_t lo = (uint64_t)ByteOrder_ReadBE32(bytes + 4U);
    return (hi << 32U) | lo;
}

static inline int64_t ByteOrder_ReadBE64S(const void *p)
{
    return (int64_t)ByteOrder_ReadBE64(p);
}

/* =========================================================================
 * 4. 大端模式 (Big-Endian) 写入
 * ========================================================================= */

static inline void ByteOrder_WriteBE16(void *p, uint16_t val)
{
    uint8_t *bytes = (uint8_t *)p;
    bytes[0] = (uint8_t)((val >> 8U) & 0xFFU);
    bytes[1] = (uint8_t)(val & 0xFFU);
}

static inline void ByteOrder_WriteBE16S(void *p, int16_t val)
{
    ByteOrder_WriteBE16(p, (uint16_t)val);
}

static inline void ByteOrder_WriteBE32(void *p, uint32_t val)
{
    uint8_t *bytes = (uint8_t *)p;
    bytes[0] = (uint8_t)((val >> 24U) & 0xFFU);
    bytes[1] = (uint8_t)((val >> 16U) & 0xFFU);
    bytes[2] = (uint8_t)((val >> 8U) & 0xFFU);
    bytes[3] = (uint8_t)(val & 0xFFU);
}

static inline void ByteOrder_WriteBE32S(void *p, int32_t val)
{
    ByteOrder_WriteBE32(p, (uint32_t)val);
}

static inline void ByteOrder_WriteBE64(void *p, uint64_t val)
{
    uint8_t *bytes = (uint8_t *)p;
    ByteOrder_WriteBE32(bytes, (uint32_t)((val >> 32U) & 0xFFFFFFFFU));
    ByteOrder_WriteBE32(bytes + 4U, (uint32_t)(val & 0xFFFFFFFFU));
}

static inline void ByteOrder_WriteBE64S(void *p, int64_t val)
{
    ByteOrder_WriteBE64(p, (uint64_t)val);
}

/* =========================================================================
 * 5. 字节组合与端序翻转辅助
 * ========================================================================= */

static inline uint16_t ByteOrder_MakeLE16(uint8_t b0, uint8_t b1)
{
    return (uint16_t)(((uint16_t)b0) | (((uint16_t)b1) << 8U));
}

static inline uint32_t ByteOrder_MakeLE32(uint8_t b0, uint8_t b1, uint8_t b2, uint8_t b3)
{
    return ((uint32_t)b0) |
           (((uint32_t)b1) << 8U) |
           (((uint32_t)b2) << 16U) |
           (((uint32_t)b3) << 24U);
}

static inline uint16_t ByteOrder_MakeBE16(uint8_t b0, uint8_t b1)
{
    return (uint16_t)((((uint16_t)b0) << 8U) | ((uint16_t)b1));
}

static inline uint32_t ByteOrder_MakeBE32(uint8_t b0, uint8_t b1, uint8_t b2, uint8_t b3)
{
    return (((uint32_t)b0) << 24U) |
           (((uint32_t)b1) << 16U) |
           (((uint32_t)b2) << 8U) |
           ((uint32_t)b3);
}

static inline uint16_t ByteOrder_Swap16(uint16_t val)
{
    return (uint16_t)(((val & 0x00FFU) << 8U) |
                      ((val & 0xFF00U) >> 8U));
}

static inline uint32_t ByteOrder_Swap32(uint32_t val)
{
    return (((val & 0x000000FFU) << 24U) |
            ((val & 0x0000FF00U) << 8U) |
            ((val & 0x00FF0000U) >> 8U) |
            ((val & 0xFF000000U) >> 24U));
}

static inline uint64_t ByteOrder_Swap64(uint64_t val)
{
    const uint64_t lo = (uint64_t)ByteOrder_Swap32((uint32_t)(val & 0xFFFFFFFFU));
    const uint64_t hi = (uint64_t)ByteOrder_Swap32((uint32_t)((val >> 32U) & 0xFFFFFFFFU));
    return (lo << 32U) | hi;
}

#ifdef __cplusplus
}
#endif

#endif /* PLAT_BASE_BYTE_ORDER_H */
