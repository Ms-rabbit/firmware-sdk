/*!
    \file       test_eskin_hw_c.c
    \brief      纯 C11 严格兼容门禁：验证 sdk/tactile/eskin_hw.h 在 -std=c11 -pedantic-errors 下零告警编译
*/
#include "sdk/tactile/eskin_hw.h"

static void dummySelectRow(void *ctx, uint8_t row)
{
    (void)ctx;
    (void)row;
}

static void dummySelectCol(void *ctx, uint8_t col)
{
    (void)ctx;
    (void)col;
}

int main(void)
{
    const ESkinHwOps_t bad_ops  = {NULL, NULL, dummySelectCol, NULL};
    const ESkinHwOps_t good_ops = {NULL, dummySelectRow, dummySelectCol, NULL};

    if (ESkinHw_IsValid(&bad_ops))
    {
        return 1;
    }
    if (!ESkinHw_IsValid(&good_ops))
    {
        return 2;
    }
    return 0;
}
