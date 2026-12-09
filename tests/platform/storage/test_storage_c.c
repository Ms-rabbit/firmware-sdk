/*!
    \file       test_storage_c.c
    \brief      纯 C11 (-pedantic-errors) 严格兼容校验：确保 plat/storage 可在 Bootloader 中零 C++ 污染编译
*/
#include "plat/storage/storage_block.h"
#include "plat/storage/storage_journal.h"
#include <stdio.h>
#include <string.h>

#define C_CHECK(expr)                                                        \
    do {                                                                     \
        if (!(expr)) {                                                       \
            fprintf(stderr, "FAIL: %s:%d: %s\n", __FILE__, __LINE__, #expr); \
            return 1;                                                        \
        }                                                                    \
    } while (0)

typedef struct {
    uint8_t mem[4096];
} TinyFlash_t;

static int tinyRead(void *ctx, uint32_t addr, void *dst, uint32_t len) {
    TinyFlash_t *f = (TinyFlash_t *)ctx;
    if ((addr + len) > sizeof(f->mem)) {
        return -1;
    }
    memcpy(dst, &f->mem[addr], len);
    return 0;
}

static int tinyProgram8(void *ctx, uint32_t addr, uint64_t value) {
    TinyFlash_t *f = (TinyFlash_t *)ctx;
    if (((addr % 8U) != 0U) || ((addr + 8U) > sizeof(f->mem))) {
        return -1;
    }
    for (uint32_t i = 0U; i < 8U; ++i) {
        if (f->mem[addr + i] != 0xFFU) {
            return -1;
        }
        f->mem[addr + i] = (uint8_t)(value >> (8U * i));
    }
    return 0;
}

static int tinyErase(void *ctx, uint32_t addr) {
    TinyFlash_t *f = (TinyFlash_t *)ctx;
    if ((addr != 0U) && (addr != 2048U)) {
        return -1;
    }
    memset(&f->mem[addr], 0xFF, 2048U);
    return 0;
}

static const StorageHwOps_t kTinyOps = {NULL, NULL, NULL, NULL, tinyRead, tinyProgram8, tinyErase};

int main(void) {
    TinyFlash_t flash;
    memset(flash.mem, 0xFF, sizeof(flash.mem));

    const StorageBlock_Config_t blk_cfg = {
        &kTinyOps, &flash, 0U, 2048U, STORAGE_BLOCK_MAGIC_DEFAULT, STORAGE_BLOCK_COMMIT_DEFAULT,
        4U};
    const uint8_t payload[4] = {9U, 0U, 0U, 0U};
    StorageBlock_Snapshot_t snap;
    C_CHECK(StorageBlock_Read(&blk_cfg, &snap) == STORAGE_BLOCK_EMPTY);
    C_CHECK(StorageBlock_Write(&blk_cfg, payload) == STORAGE_BLOCK_OK);
    C_CHECK(StorageBlock_Read(&blk_cfg, &snap) == STORAGE_BLOCK_OK);
    C_CHECK((snap.payload[0] == 9U) && (snap.generation == 1U));

    memset(flash.mem, 0xFF, sizeof(flash.mem));
    const StorageJournal_Config_t jrn_cfg = {&kTinyOps,
                                             &flash,
                                             0U,
                                             2048U,
                                             STORAGE_JOURNAL_MAGIC_DEFAULT,
                                             STORAGE_JOURNAL_COMMIT_DEFAULT};
    uint32_t count = 0U;
    C_CHECK(StorageJournal_Format(&jrn_cfg) == STORAGE_JOURNAL_OK);
    C_CHECK(StorageJournal_Advance(&jrn_cfg, &count) == STORAGE_JOURNAL_OK);
    C_CHECK(count == 1U);

    puts("PASS: test_storage_c (strict C11)");
    return 0;
}
