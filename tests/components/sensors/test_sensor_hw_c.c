/*!
    \file       test_sensor_hw_c.c
    \brief      纯 C11 (-pedantic-errors) 严格兼容校验：确保 ma600_hw.h 与 strain_hw.h 可被 C BSP 直接引用
*/
#include "sdk/encoder/ma600_hw.h"
#include "sdk/strain/strain_hw.h"
#include <stdio.h>

#define C_CHECK(expr)                                                        \
    do {                                                                     \
        if (!(expr)) {                                                       \
            fprintf(stderr, "FAIL: %s:%d: %s\n", __FILE__, __LINE__, #expr); \
            return 1;                                                        \
        }                                                                    \
    } while (0)

static void stubSetCs(void *ctx, bool is_high) {
    (void)ctx;
    (void)is_high;
}
static void stubDelayUs(void *ctx, uint32_t us) {
    (void)ctx;
    (void)us;
}
static bool stubTransfer(void *ctx, uint16_t tx, uint16_t *rx) {
    (void)ctx;
    (void)tx;
    if (rx != NULL) {
        *rx = 1000U;
    }
    return true;
}

static bool stubGetAdc(void *ctx, uint8_t ch, uint16_t *out) {
    (void)ctx;
    (void)ch;
    if (out != NULL) {
        *out = 2048U;
    }
    return true;
}
static bool stubSetDac(void *ctx, uint8_t ch, uint16_t val) {
    (void)ctx;
    (void)ch;
    (void)val;
    return true;
}
static void stubDelayMs(void *ctx, uint32_t ms) {
    (void)ctx;
    (void)ms;
}

int main(void) {
    const Ma600HwOps_t ma_ops = {NULL, stubSetCs, stubDelayUs, stubTransfer, NULL, NULL};
    C_CHECK(Ma600Hw_IsValid(&ma_ops));
    C_CHECK(!Ma600Hw_IsValid(NULL));

    const StrainHwOps_t st_ops = {NULL, stubGetAdc, stubSetDac, stubDelayMs};
    C_CHECK(StrainHw_IsValid(&st_ops));
    C_CHECK(!StrainHw_IsValid(NULL));

    puts("PASS: test_sensor_hw_c (strict C11)");
    return 0;
}
