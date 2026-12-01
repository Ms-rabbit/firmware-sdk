/*!
    \file       storage_journal.c
    \brief      通用扇区环形追加单调计数日志引擎实现
*/
#include "plat/storage/storage_journal.h"
#include "plat/base/byte_order.h"
#include "plat/base/crc32.h"
#include <string.h>

/* =========================================================================
 * 1. 内部校验与会话钩子辅助
 * ========================================================================= */

static inline void callBeginRead(const StorageJournal_Config_t *p_cfg)
{
    if (p_cfg->hw_ops->begin_read != NULL)
    {
        p_cfg->hw_ops->begin_read(p_cfg->hw_ctx);
    }
}

static inline void callEndRead(const StorageJournal_Config_t *p_cfg)
{
    if (p_cfg->hw_ops->end_read != NULL)
    {
        p_cfg->hw_ops->end_read(p_cfg->hw_ctx);
    }
}

static inline void callBeginWrite(const StorageJournal_Config_t *p_cfg)
{
    if (p_cfg->hw_ops->begin_write != NULL)
    {
        p_cfg->hw_ops->begin_write(p_cfg->hw_ctx);
    }
}

static inline void callEndWrite(const StorageJournal_Config_t *p_cfg)
{
    if (p_cfg->hw_ops->end_write != NULL)
    {
        p_cfg->hw_ops->end_write(p_cfg->hw_ctx);
    }
}

static bool isConfigValid(const StorageJournal_Config_t *p_cfg)
{
    if ((p_cfg == NULL) || !StorageHw_IsValid(p_cfg->hw_ops))
    {
        return false;
    }
    if ((p_cfg->total_size < STORAGE_JOURNAL_RECORD_SIZE) ||
        ((p_cfg->total_size % STORAGE_JOURNAL_RECORD_SIZE) != 0U) ||
        (p_cfg->base_addr > (UINT32_MAX - p_cfg->total_size)))
    {
        return false;
    }
    return true;
}

static StorageJournal_Result_t writeRecord(const StorageJournal_Config_t *p_cfg,
                                           uint32_t address,
                                           uint32_t count)
{
    uint8_t rec[STORAGE_JOURNAL_RECORD_SIZE];
    uint8_t check[STORAGE_JOURNAL_RECORD_SIZE];
    memset(rec, 0, sizeof(rec));

    ByteOrder_WriteLE32(rec, p_cfg->magic);
    ByteOrder_WriteLE32(rec + 4U, count);
    ByteOrder_WriteLE32(rec + 8U, count);
    ByteOrder_WriteLE32(rec + 16U, Crc32_Compute(rec, 16U));
    ByteOrder_WriteLE64(rec + 24U, p_cfg->commit_marker);

    for (uint32_t i = 0U; i < STORAGE_JOURNAL_RECORD_SIZE; i += 8U)
    {
        if (p_cfg->hw_ops->program8(p_cfg->hw_ctx, address + i, ByteOrder_ReadLE64(rec + i)) != 0)
        {
            return STORAGE_JOURNAL_IO;
        }
    }

    if ((p_cfg->hw_ops->read(p_cfg->hw_ctx, address, check, STORAGE_JOURNAL_RECORD_SIZE) != 0) ||
        (memcmp(rec, check, STORAGE_JOURNAL_RECORD_SIZE) != 0))
    {
        return STORAGE_JOURNAL_IO;
    }

    return STORAGE_JOURNAL_OK;
}

static bool isRecordValid(const uint8_t *p_rec,
                          uint32_t *p_out_count,
                          uint32_t expected_magic,
                          uint64_t expected_commit)
{
    if (ByteOrder_ReadLE32(p_rec) != expected_magic)
    {
        return false;
    }

    const uint32_t c1 = ByteOrder_ReadLE32(p_rec + 4U);
    const uint32_t c2 = ByteOrder_ReadLE32(p_rec + 8U);
    if (c1 != c2)
    {
        return false;
    }
    if (ByteOrder_ReadLE32(p_rec + 12U) != 0U)
    {
        return false;
    }
    if (ByteOrder_ReadLE32(p_rec + 16U) != Crc32_Compute(p_rec, 16U))
    {
        return false;
    }
    if (ByteOrder_ReadLE32(p_rec + 20U) != 0U)
    {
        return false;
    }
    if (ByteOrder_ReadLE64(p_rec + 24U) != expected_commit)
    {
        return false;
    }

    if (p_out_count != NULL)
    {
        *p_out_count = c1;
    }
    return true;
}

static StorageJournal_Result_t scanJournal(const StorageJournal_Config_t *p_cfg,
                                           uint32_t *p_out_latest_count,
                                           uint32_t *p_out_next_offset)
{
    const uint32_t num_slots = p_cfg->total_size / STORAGE_JOURNAL_RECORD_SIZE;
    uint8_t        rec[STORAGE_JOURNAL_RECORD_SIZE];
    int            state        = 0; /* 0: 寻首条记录, 1: 顺序递增扫描中, 2: 已进入空白区 */
    uint32_t       latest_count = 0U;
    uint32_t       next_offset  = 0U;

    for (uint32_t i = 0U; i < num_slots; ++i)
    {
        const uint32_t offset = i * STORAGE_JOURNAL_RECORD_SIZE;
        if (p_cfg->hw_ops->read(p_cfg->hw_ctx,
                                p_cfg->base_addr + offset,
                                rec,
                                STORAGE_JOURNAL_RECORD_SIZE) != 0)
        {
            return STORAGE_JOURNAL_IO;
        }

        uint32_t count = 0U;
        if (state == 0)
        {
            if (isRecordValid(rec, &count, p_cfg->magic, p_cfg->commit_marker))
            {
                state        = 1;
                latest_count = count;
                next_offset  = offset + STORAGE_JOURNAL_RECORD_SIZE;
            }
            else if (Storage_IsBlank(rec, STORAGE_JOURNAL_RECORD_SIZE))
            {
                for (uint32_t j = i + 1U; j < num_slots; ++j)
                {
                    if (p_cfg->hw_ops->read(p_cfg->hw_ctx,
                                            p_cfg->base_addr + (j * STORAGE_JOURNAL_RECORD_SIZE),
                                            rec,
                                            STORAGE_JOURNAL_RECORD_SIZE) != 0)
                    {
                        return STORAGE_JOURNAL_IO;
                    }
                    if (!Storage_IsBlank(rec, STORAGE_JOURNAL_RECORD_SIZE))
                    {
                        return STORAGE_JOURNAL_CORRUPT;
                    }
                }
                return STORAGE_JOURNAL_UNINITIALIZED;
            }
            else
            {
                return STORAGE_JOURNAL_CORRUPT;
            }
        }
        else if (state == 1)
        {
            if (isRecordValid(rec, &count, p_cfg->magic, p_cfg->commit_marker))
            {
                if (count != (latest_count + 1U))
                {
                    return STORAGE_JOURNAL_CORRUPT;
                }
                latest_count = count;
                next_offset  = offset + STORAGE_JOURNAL_RECORD_SIZE;
            }
            else if (Storage_IsBlank(rec, STORAGE_JOURNAL_RECORD_SIZE))
            {
                state = 2;
            }
            else
            {
                return STORAGE_JOURNAL_CORRUPT;
            }
        }
        else
        {
            if (!Storage_IsBlank(rec, STORAGE_JOURNAL_RECORD_SIZE))
            {
                return STORAGE_JOURNAL_CORRUPT;
            }
        }
    }

    if (state == 0)
    {
        return STORAGE_JOURNAL_UNINITIALIZED;
    }

    if (p_out_latest_count != NULL)
    {
        *p_out_latest_count = latest_count;
    }
    if (p_out_next_offset != NULL)
    {
        *p_out_next_offset = next_offset;
    }
    return STORAGE_JOURNAL_OK;
}

/* =========================================================================
 * 2. 公共 API 实现
 * ========================================================================= */

StorageJournal_Result_t StorageJournal_ReadCurrent(const StorageJournal_Config_t *p_cfg,
                                                   uint32_t *p_out_count)
{
    if ((p_out_count == NULL) || !isConfigValid(p_cfg))
    {
        return STORAGE_JOURNAL_INVALID;
    }

    callBeginRead(p_cfg);
    uint32_t                      count    = 0U;
    uint32_t                      next_off = 0U;
    const StorageJournal_Result_t res      = scanJournal(p_cfg, &count, &next_off);
    callEndRead(p_cfg);

    if (res == STORAGE_JOURNAL_OK)
    {
        *p_out_count = count;
    }
    return res;
}

StorageJournal_Result_t StorageJournal_Advance(const StorageJournal_Config_t *p_cfg,
                                               uint32_t *p_out_new_count)
{
    if ((p_out_new_count == NULL) || !isConfigValid(p_cfg))
    {
        return STORAGE_JOURNAL_INVALID;
    }

    callBeginWrite(p_cfg);

    uint32_t                      count       = 0U;
    uint32_t                      next_offset = 0U;
    const StorageJournal_Result_t res         = scanJournal(p_cfg, &count, &next_offset);

    if (res != STORAGE_JOURNAL_OK)
    {
        callEndWrite(p_cfg);
        return res;
    }

    if (count == UINT32_MAX)
    {
        callEndWrite(p_cfg);
        return STORAGE_JOURNAL_EXHAUSTED;
    }

    const uint32_t          next_count = count + 1U;
    StorageJournal_Result_t w_res      = STORAGE_JOURNAL_IO;

    if (next_offset < p_cfg->total_size)
    {
        w_res = writeRecord(p_cfg, p_cfg->base_addr + next_offset, next_count);
    }
    else
    {
        if (p_cfg->hw_ops->erase_block(p_cfg->hw_ctx, p_cfg->base_addr) != 0)
        {
            callEndWrite(p_cfg);
            return STORAGE_JOURNAL_IO;
        }
        w_res = writeRecord(p_cfg, p_cfg->base_addr, next_count);
    }

    callEndWrite(p_cfg);

    if (w_res == STORAGE_JOURNAL_OK)
    {
        *p_out_new_count = next_count;
    }
    return w_res;
}

StorageJournal_Result_t StorageJournal_Format(const StorageJournal_Config_t *p_cfg)
{
    if (!isConfigValid(p_cfg))
    {
        return STORAGE_JOURNAL_INVALID;
    }

    callBeginWrite(p_cfg);

    if (p_cfg->hw_ops->erase_block(p_cfg->hw_ctx, p_cfg->base_addr) != 0)
    {
        callEndWrite(p_cfg);
        return STORAGE_JOURNAL_IO;
    }

    const StorageJournal_Result_t res = writeRecord(p_cfg, p_cfg->base_addr, 0U);
    callEndWrite(p_cfg);
    return res;
}
