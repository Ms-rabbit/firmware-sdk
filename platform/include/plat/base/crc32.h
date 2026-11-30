/*!
    \file       crc32.h
    \brief      标准 IEEE 802.3 / ISO-HDLC CRC-32 校验算子 (C11 / C++17 通用)
    \details    多项式: 0xEDB88320 (反转形式)，初始值 0xFFFFFFFF，终值按位取反。
                标准校验向量: "123456789" -> 0xCBF43926。
                注意: CRC-32 仅用于检错与存储完整性校验，不可用于安全鉴权。
*/
#ifndef PLAT_BASE_CRC32_H
#define PLAT_BASE_CRC32_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*! \brief 获取流式 CRC-32 初始状态值 */
static inline uint32_t Crc32_Init(void)
{
    return UINT32_C(0xFFFFFFFF);
}

/*! \brief 增量喂入一段字节流更新 CRC-32 状态 (length == 0 或 data == NULL 时原样返回) */
uint32_t Crc32_Update(uint32_t state, const uint8_t *data, size_t length);

/*! \brief 结束流式计算并输出最终 CRC-32 校验码 */
static inline uint32_t Crc32_Final(uint32_t state)
{
    return ~state;
}

/*! \brief 一次性计算单段连续缓冲区的 CRC-32 校验码 (仅当 length == 0 时允许 data 为 NULL) */
uint32_t Crc32_Compute(const uint8_t *data, size_t length);

#ifdef __cplusplus
}
#endif

#endif /* PLAT_BASE_CRC32_H */
