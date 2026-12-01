/*!
    \file       test_ota_c.c
    \brief      纯 C11 (-pedantic-errors) 严格兼容校验：sdk::ota_protocol + sdk::boot_record
*/
#include "sdk/ota/boot_record.h"
#include "sdk/ota/ota_protocol.h"
#include <stdio.h>
#include <string.h>

#define C_CHECK(expr)                                                               \
    do {                                                                            \
        if (!(expr)) {                                                              \
            fprintf(stderr, "FAIL: %s:%d: %s\n", __FILE__, __LINE__, #expr);        \
            return 1;                                                               \
        }                                                                           \
    } while (0)

typedef struct {
    uint32_t base_addr;
    uint32_t sector_size;
    uint8_t  mem[8192];
} TinyFlash_t;

static int tinyRead(void *ctx, uint32_t addr, void *dst, uint32_t len)
{
    TinyFlash_t *f = (TinyFlash_t *)ctx;
    if ((addr < f->base_addr) || ((addr - f->base_addr + len) > sizeof(f->mem)))
    {
        return -1;
    }
    memcpy(dst, &f->mem[addr - f->base_addr], len);
    return 0;
}

static int tinyProgram8(void *ctx, uint32_t addr, uint64_t val)
{
    TinyFlash_t *f = (TinyFlash_t *)ctx;
    if (((addr % 8U) != 0U) || (addr < f->base_addr) || ((addr - f->base_addr + 8U) > sizeof(f->mem)))
    {
        return -1;
    }
    const uint32_t off = addr - f->base_addr;
    for (uint32_t i = 0U; i < 8U; ++i)
    {
        f->mem[off + i] = (uint8_t)(val >> (8U * i));
    }
    return 0;
}

static int tinyErase(void *ctx, uint32_t addr)
{
    TinyFlash_t *f = (TinyFlash_t *)ctx;
    if ((addr < f->base_addr) || (((addr - f->base_addr) % f->sector_size) != 0U))
    {
        return -1;
    }
    const uint32_t off = addr - f->base_addr;
    if ((off + f->sector_size) > sizeof(f->mem))
    {
        return -1;
    }
    memset(&f->mem[off], 0xFF, f->sector_size);
    return 0;
}

static const StorageHwOps_t kTinyFlashOps = {
    NULL, NULL, NULL, NULL, tinyRead, tinyProgram8, tinyErase
};

int main(void)
{
    /* 1. ota_protocol 纯 C11 校验 */
    const uint8_t uid[12] = {1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U, 9U, 10U, 11U, 12U};
    ota_frame_t   req_frame;
    ota_build_enter_req(&req_frame, 3U, 0x11223344U, uid, 7U);

    ota_enter_req_t parsed;
    C_CHECK(ota_parse_enter_req(req_frame.id, req_frame.data, req_frame.len, 3U, &parsed));
    C_CHECK(parsed.token == 0x11223344U);
    C_CHECK(parsed.boot_counter == 7U);
    C_CHECK(memcmp(parsed.device_uid, uid, 12U) == 0);

    /* 2. boot_record 纯 C11 校验 */
    TinyFlash_t flash;
    flash.base_addr   = 0x08070000U;
    flash.sector_size = 4096U;
    memset(flash.mem, 0xFF, sizeof(flash.mem));

    const BootRecord_Store_t store = BootRecord_MakeStore(&kTinyFlashOps, &flash, 0x08070000U, 4096U);
    BootRecord_t             rec;
    memset(&rec, 0, sizeof(rec));
    rec.state        = BOOT_RECORD_STATE_REQUESTED;
    rec.image_length = 65536U;
    rec.sha256[0]    = 0xABU;
    C_CHECK(BootRecord_Write(&store, &rec));

    BootRecord_t out_rec;
    bool         allow_boot = false;
    C_CHECK(BootRecord_AdvanceTrial(&store, &out_rec, &allow_boot));
    C_CHECK(allow_boot);
    C_CHECK(out_rec.state == BOOT_RECORD_STATE_TRIAL);
    C_CHECK(out_rec.attempt_count == 1U);
    C_CHECK(BootRecord_Confirm(&store));

    C_CHECK(BootRecord_Read(&store, &out_rec));
    C_CHECK(out_rec.state == BOOT_RECORD_STATE_CONFIRMED);

    puts("PASS: test_ota_c (strict C11)");
    return 0;
}
