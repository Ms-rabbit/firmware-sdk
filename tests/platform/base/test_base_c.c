/*!
    \file       test_base_c.c
    \brief      纯 C11 (-pedantic-errors) 兼容与冒烟测试：锁死 plat/base C 头文件无 C++ 污染
*/
#include "plat/base/byte_order.h"
#include "plat/base/crc32.h"
#include "plat/base/sha256.h"
#include "plat/base/status.h"
#include <stdio.h>
#include <string.h>

#define C_CHECK(expr)                                                        \
    do {                                                                     \
        if (!(expr)) {                                                       \
            fprintf(stderr, "FAIL: %s:%d: %s\n", __FILE__, __LINE__, #expr); \
            return 1;                                                        \
        }                                                                    \
    } while (0)

int main(void) {
    uint8_t buf[16] = {0};
    ByteOrder_WriteLE32(buf + 1, 0x12345678U);
    C_CHECK(ByteOrder_ReadLE32(buf + 1) == 0x12345678U);

    const uint8_t check_vec[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    C_CHECK(Crc32_Compute(check_vec, sizeof(check_vec)) == UINT32_C(0xCBF43926));
    C_CHECK(Crc32_Compute(NULL, 0U) == 0U);

    uint8_t digest[PLAT_SHA256_DIGEST_SIZE];
    Sha256_Compute(NULL, 0U, digest);
    static const uint8_t kEmptySha256[32] = {0xe3, 0xb0, 0xc4, 0x42, 0x98, 0xfc, 0x1c, 0x14,
                                             0x9a, 0xfb, 0xf4, 0xc8, 0x99, 0x6f, 0xb9, 0x24,
                                             0x27, 0xae, 0x41, 0xe4, 0x64, 0x9b, 0x93, 0x4c,
                                             0xa4, 0x95, 0x99, 0x1b, 0x78, 0x52, 0xb8, 0x55};
    C_CHECK(memcmp(digest, kEmptySha256, sizeof(digest)) == 0);

    C_CHECK(Status_IsOk(STATUS_OK));
    C_CHECK(!Status_IsOk(STATUS_ERR_PARAM));
    C_CHECK(strcmp(Status_GetName(STATUS_OK), "OK") == 0);
    C_CHECK(strcmp(Status_GetName(STATUS_ERR_HARDWARE), "ERR_HARDWARE") == 0);
    C_CHECK(strcmp(Status_GetName(STATUS_ERR_RANGE), "ERR_RANGE") == 0);
    C_CHECK(strcmp(Status_GetName(STATUS_ERR_FAULT), "ERR_FAULT") == 0);

    puts("PASS: test_base_c (strict C11)");
    return 0;
}
