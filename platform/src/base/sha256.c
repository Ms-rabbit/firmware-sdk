/*!
    \file       sha256.c
    \brief      标准 FIPS 180-4 SHA-256 哈希摘要实现
*/
#include "plat/base/sha256.h"
#include "plat/base/byte_order.h"
#include <string.h>

static const uint32_t kSha256K[64] = {
    0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
    0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
    0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
    0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
    0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
    0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
    0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
    0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u
};

static inline uint32_t sha256Rotr(uint32_t x, unsigned int n)
{
    return (x >> n) | (x << (32u - n));
}

static void sha256Transform(Sha256_Ctx_t *ctx, const uint8_t block[64])
{
    uint32_t w[64];
    for (unsigned int i = 0u; i < 16u; ++i)
    {
        w[i] = ByteOrder_ReadBE32(block + (4u * i));
    }
    for (unsigned int i = 16u; i < 64u; ++i)
    {
        const uint32_t s0 = sha256Rotr(w[i - 15u], 7u) ^ sha256Rotr(w[i - 15u], 18u) ^ (w[i - 15u] >> 3u);
        const uint32_t s1 = sha256Rotr(w[i - 2u], 17u) ^ sha256Rotr(w[i - 2u], 19u) ^ (w[i - 2u] >> 10u);
        w[i] = w[i - 16u] + s0 + w[i - 7u] + s1;
    }

    uint32_t a = ctx->state[0];
    uint32_t b = ctx->state[1];
    uint32_t c = ctx->state[2];
    uint32_t d = ctx->state[3];
    uint32_t e = ctx->state[4];
    uint32_t f = ctx->state[5];
    uint32_t g = ctx->state[6];
    uint32_t h = ctx->state[7];

    for (unsigned int i = 0u; i < 64u; ++i)
    {
        const uint32_t sum1 = sha256Rotr(e, 6u) ^ sha256Rotr(e, 11u) ^ sha256Rotr(e, 25u);
        const uint32_t ch   = (e & f) ^ ((~e) & g);
        const uint32_t t1   = h + sum1 + ch + kSha256K[i] + w[i];
        const uint32_t sum0 = sha256Rotr(a, 2u) ^ sha256Rotr(a, 13u) ^ sha256Rotr(a, 22u);
        const uint32_t maj  = (a & b) ^ (a & c) ^ (b & c);
        const uint32_t t2   = sum0 + maj;

        h = g;
        g = f;
        f = e;
        e = d + t1;
        d = c;
        c = b;
        b = a;
        a = t1 + t2;
    }

    ctx->state[0] += a;
    ctx->state[1] += b;
    ctx->state[2] += c;
    ctx->state[3] += d;
    ctx->state[4] += e;
    ctx->state[5] += f;
    ctx->state[6] += g;
    ctx->state[7] += h;
}

void Sha256_Init(Sha256_Ctx_t *ctx)
{
    static const uint32_t kInitial[8] = {
        0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
        0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u
    };

    if (ctx == NULL)
    {
        return;
    }
    memcpy(ctx->state, kInitial, sizeof(kInitial));
    ctx->total_bytes = 0u;
    ctx->used        = 0u;
}

void Sha256_Update(Sha256_Ctx_t *ctx, const uint8_t *data, size_t length)
{
    if ((ctx == NULL) || (data == NULL) || (length == 0u))
    {
        return;
    }

    ctx->total_bytes += (uint64_t)length;
    while (length > 0u)
    {
        size_t chunk = 64u - ctx->used;
        if (chunk > length)
        {
            chunk = length;
        }
        memcpy(ctx->buffer + ctx->used, data, chunk);
        ctx->used += (uint32_t)chunk;
        data      += chunk;
        length    -= chunk;
        if (ctx->used == 64u)
        {
            sha256Transform(ctx, ctx->buffer);
            ctx->used = 0u;
        }
    }
}

void Sha256_Final(Sha256_Ctx_t *ctx, uint8_t digest[PLAT_SHA256_DIGEST_SIZE])
{
    if ((ctx == NULL) || (digest == NULL))
    {
        return;
    }

    const uint64_t total_bits = ctx->total_bytes * UINT64_C(8);
    ctx->buffer[ctx->used++] = 0x80u;
    if (ctx->used > 56u)
    {
        memset(ctx->buffer + ctx->used, 0, 64u - ctx->used);
        sha256Transform(ctx, ctx->buffer);
        ctx->used = 0u;
    }
    memset(ctx->buffer + ctx->used, 0, 56u - ctx->used);
    ByteOrder_WriteBE64(ctx->buffer + 56u, total_bits);
    sha256Transform(ctx, ctx->buffer);

    for (unsigned int i = 0u; i < 8u; ++i)
    {
        ByteOrder_WriteBE32(digest + (4u * i), ctx->state[i]);
    }
}

void Sha256_Compute(const uint8_t *data, size_t length, uint8_t digest[PLAT_SHA256_DIGEST_SIZE])
{
    Sha256_Ctx_t ctx;
    Sha256_Init(&ctx);
    Sha256_Update(&ctx, data, length);
    Sha256_Final(&ctx, digest);
}
