/*!
    \file       sha256.h
    \brief      标准 FIPS 180-4 SHA-256 哈希摘要实现 (C11 / C++17 通用)
    \details    1. 零动态内存分配，全静态上下文 (Sha256_Ctx_t)，适配 Bootloader 与 MCU；
                2. 支持流式分段喂入 (Init -> Update* -> Final) 与一次性便捷计算 (Compute)；
                3. 调用 Final 后上下文已被消费，复用前需重新调用 Sha256_Init()。
*/
#ifndef PLAT_BASE_SHA256_H
#define PLAT_BASE_SHA256_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PLAT_SHA256_DIGEST_SIZE 32U

typedef struct {
    uint32_t state[8];
    uint64_t total_bytes;
    uint32_t used;
    uint8_t  buffer[64];
} Sha256_Ctx_t;

/*! \brief 初始化 SHA-256 上下文 */
void Sha256_Init(Sha256_Ctx_t *ctx);

/*! \brief 增量喂入数据块 (length == 0 或 data == NULL 时静默跳过) */
void Sha256_Update(Sha256_Ctx_t *ctx, const uint8_t *data, size_t length);

/*! \brief 完成填充并输出 32 字节摘要 (digest 不可为 NULL) */
void Sha256_Final(Sha256_Ctx_t *ctx, uint8_t digest[PLAT_SHA256_DIGEST_SIZE]);

/*! \brief 一次性计算连续缓冲区的 32 字节 SHA-256 摘要 */
void Sha256_Compute(const uint8_t *data, size_t length, uint8_t digest[PLAT_SHA256_DIGEST_SIZE]);

#ifdef __cplusplus
}
#endif

#endif /* PLAT_BASE_SHA256_H */
