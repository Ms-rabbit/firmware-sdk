/*!
    \file       storage_block.c
    \brief      通用双副本 Ping-Pong A/B 块存储引擎实现
*/
#include "plat/storage/storage_block.h"
#include "plat/base/byte_order.h"
#include "plat/base/crc32.h"
#include <string.h>

/* =========================================================================
 * 1. 内部几何与会话钩子辅助
 * ========================================================================= */

static inline uint16_t getPayloadSize(const StorageBlock_Config_t *p_cfg)
{
    return (p_cfg->payload_size == 0U) ? 4U : p_cfg->payload_size;
}

static inline uint32_t getCrcOffset(uint16_t payload_size)
{
    return 12U + (uint32_t)payload_size;
}

static inline uint32_t getReservedOffset(uint16_t payload_size)
{
    return 16U + (uint32_t)payload_size;
}

static inline uint32_t getCommitOffset(uint16_t payload_size)
{
    /* magic(4) + ver(2) + len(2) + gen(4) + payload(N) + crc(4) + reserved(4) 向上 8B 对齐 */
    return (20U + (uint32_t)payload_size + 7U) & ~UINT32_C(7);
}

static inline uint16_t getRecordLen(uint16_t payload_size)
{
    return (uint16_t)(getCommitOffset(payload_size) + 8U);
}

static inline void callBeginRead(const StorageBlock_Config_t *p_cfg)
{
    if (p_cfg->hw_ops->begin_read != NULL)
    {
        p_cfg->hw_ops->begin_read(p_cfg->hw_ctx);
    }
}

static inline void callEndRead(const StorageBlock_Config_t *p_cfg)
{
    if (p_cfg->hw_ops->end_read != NULL)
    {
        p_cfg->hw_ops->end_read(p_cfg->hw_ctx);
    }
}

static inline void callBeginWrite(const StorageBlock_Config_t *p_cfg)
{
    if (p_cfg->hw_ops->begin_write != NULL)
    {
        p_cfg->hw_ops->begin_write(p_cfg->hw_ctx);
    }
}

static inline void callEndWrite(const StorageBlock_Config_t *p_cfg)
{
    if (p_cfg->hw_ops->end_write != NULL)
    {
        p_cfg->hw_ops->end_write(p_cfg->hw_ctx);
    }
}

static bool isConfigValid(const StorageBlock_Config_t *p_cfg, uint16_t *p_out_payload_size, uint16_t *p_out_rec_len)
{
    if ((p_cfg == NULL) || !StorageHw_IsValid(p_cfg->hw_ops))
    {
        return false;
    }

    const uint16_t payload_size = getPayloadSize(p_cfg);
    if (payload_size > STORAGE_BLOCK_PAYLOAD_MAX)
    {
        return false;
    }

    const uint16_t rec_len = getRecordLen(payload_size);
    if ((p_cfg->block_size < (uint32_t)rec_len) ||
        (p_cfg->block_size > (UINT32_MAX / 2U)) ||
        (p_cfg->base_addr > (UINT32_MAX - (2U * p_cfg->block_size))))
    {
        return false;
    }

    *p_out_payload_size = payload_size;
    *p_out_rec_len      = rec_len;
    return true;
}

static bool isRecordValid(const uint8_t *p_rec,
                          uint32_t expected_magic,
                          uint64_t expected_commit,
                          uint16_t expected_rec_len,
                          uint16_t payload_size)
{
    if (ByteOrder_ReadLE32(p_rec) != expected_magic)
    {
        return false;
    }
    /* Version 1.0 */
    if ((p_rec[4] != 1U) || (p_rec[5] != 0U))
    {
        return false;
    }
    if (ByteOrder_ReadLE16(p_rec + 6U) != expected_rec_len)
    {
        return false;
    }
    if (ByteOrder_ReadLE32(p_rec + 8U) == 0U)
    {
        return false;
    }

    const uint32_t crc_offset = getCrcOffset(payload_size);
    if (ByteOrder_ReadLE32(p_rec + crc_offset) != Crc32_Compute(p_rec, crc_offset))
    {
        return false;
    }

    const uint32_t reserved_offset = getReservedOffset(payload_size);
    const uint32_t commit_offset   = getCommitOffset(payload_size);
    for (uint32_t i = reserved_offset; i < commit_offset; ++i)
    {
        if (p_rec[i] != 0U)
        {
            return false;
        }
    }

    if (ByteOrder_ReadLE64(p_rec + commit_offset) != expected_commit)
    {
        return false;
    }

    return true;
}

static StorageBlock_Result_t scanSlots(const StorageBlock_Config_t *p_cfg,
                                       uint16_t payload_size,
                                       uint16_t rec_len,
                                       StorageBlock_Snapshot_t *p_out_snapshot,
                                       int *p_out_latest_slot)
{
    *p_out_latest_slot = -1;
    uint8_t records[2][128];
    bool    is_valid[2] = {false, false};
    bool    is_dirty    = false;
    uint8_t scratch[128];

    for (unsigned int slot = 0U; slot < 2U; ++slot)
    {
        const uint32_t base = p_cfg->base_addr + (slot * p_cfg->block_size);

        if (p_cfg->hw_ops->read(p_cfg->hw_ctx, base, records[slot], rec_len) != 0)
        {
            return STORAGE_BLOCK_IO;
        }

        is_valid[slot] = isRecordValid(records[slot], p_cfg->magic, p_cfg->commit_token, rec_len, payload_size);

        for (uint32_t offset = 0U; offset < p_cfg->block_size;)
        {
            uint32_t chunk = p_cfg->block_size - offset;
            if (chunk > (uint32_t)sizeof(scratch))
            {
                chunk = (uint32_t)sizeof(scratch);
            }
            if (p_cfg->hw_ops->read(p_cfg->hw_ctx, base + offset, scratch, chunk) != 0)
            {
                return STORAGE_BLOCK_IO;
            }
            if (!Storage_IsBlank(scratch, chunk))
            {
                is_dirty = true;
            }
            offset += chunk;
        }
    }

    if (!is_valid[0] && !is_valid[1])
    {
        return is_dirty ? STORAGE_BLOCK_CORRUPT : STORAGE_BLOCK_EMPTY;
    }

    if (is_valid[0] && is_valid[1])
    {
        const uint32_t gen0 = ByteOrder_ReadLE32(records[0] + 8U);
        const uint32_t gen1 = ByteOrder_ReadLE32(records[1] + 8U);
        if ((gen0 == gen1) && (memcmp(records[0], records[1], rec_len) != 0))
        {
            return STORAGE_BLOCK_CORRUPT;
        }
    }

    int latest = 0;
    if (!is_valid[0])
    {
        latest = 1;
    }
    else if (!is_valid[1])
    {
        latest = 0;
    }
    else
    {
        const uint32_t gen0 = ByteOrder_ReadLE32(records[0] + 8U);
        const uint32_t gen1 = ByteOrder_ReadLE32(records[1] + 8U);
        latest              = (gen1 > gen0) ? 1 : 0;
    }

    *p_out_latest_slot = latest;
    memset(p_out_snapshot->payload, 0, sizeof(p_out_snapshot->payload));
    memcpy(p_out_snapshot->payload, records[latest] + 12U, payload_size);
    p_out_snapshot->payload_len = payload_size;
    p_out_snapshot->generation  = ByteOrder_ReadLE32(records[latest] + 8U);

    return STORAGE_BLOCK_OK;
}

/* =========================================================================
 * 2. 公共 API 实现
 * ========================================================================= */

StorageBlock_Result_t StorageBlock_Read(const StorageBlock_Config_t *p_cfg,
                                        StorageBlock_Snapshot_t *p_out_snapshot)
{
    uint16_t payload_size = 0U;
    uint16_t rec_len      = 0U;
    if ((p_out_snapshot == NULL) || !isConfigValid(p_cfg, &payload_size, &rec_len))
    {
        return STORAGE_BLOCK_INVALID;
    }

    callBeginRead(p_cfg);
    int slot                        = -1;
    const StorageBlock_Result_t res = scanSlots(p_cfg, payload_size, rec_len, p_out_snapshot, &slot);
    callEndRead(p_cfg);
    return res;
}

StorageBlock_Result_t StorageBlock_Write(const StorageBlock_Config_t *p_cfg,
                                         const uint8_t *p_payload)
{
    uint16_t payload_size = 0U;
    uint16_t rec_len      = 0U;
    if ((p_payload == NULL) || !isConfigValid(p_cfg, &payload_size, &rec_len))
    {
        return STORAGE_BLOCK_INVALID;
    }

    callBeginWrite(p_cfg);

    StorageBlock_Snapshot_t old_snap;
    memset(&old_snap, 0, sizeof(old_snap));
    int latest_slot                   = -1;
    const StorageBlock_Result_t state = scanSlots(p_cfg, payload_size, rec_len, &old_snap, &latest_slot);

    if ((state != STORAGE_BLOCK_OK) && (state != STORAGE_BLOCK_EMPTY))
    {
        callEndWrite(p_cfg);
        return state;
    }

    /* 内容一致时免擦除，延长 Flash 寿命 */
    if ((state == STORAGE_BLOCK_OK) && (memcmp(old_snap.payload, p_payload, payload_size) == 0))
    {
        callEndWrite(p_cfg);
        return STORAGE_BLOCK_OK;
    }

    if (old_snap.generation == UINT32_MAX)
    {
        callEndWrite(p_cfg);
        return STORAGE_BLOCK_EXHAUSTED;
    }

    const uint32_t     crc_offset    = getCrcOffset(payload_size);
    const uint32_t     commit_offset = getCommitOffset(payload_size);
    const unsigned int target_slot   = (latest_slot == 0) ? 1U : 0U;
    const uint32_t     target_addr   = p_cfg->base_addr + (target_slot * p_cfg->block_size);

    uint8_t record[128];
    uint8_t check[128];
    memset(record, 0, rec_len);

    ByteOrder_WriteLE32(record, p_cfg->magic);
    record[4] = 1U;
    record[5] = 0U;
    ByteOrder_WriteLE16(record + 6U, rec_len);
    ByteOrder_WriteLE32(record + 8U, old_snap.generation + 1U);
    memcpy(record + 12U, p_payload, payload_size);
    ByteOrder_WriteLE32(record + crc_offset, Crc32_Compute(record, crc_offset));
    ByteOrder_WriteLE64(record + commit_offset, p_cfg->commit_token);

    /* 1. 擦除对侧扇区 */
    if (p_cfg->hw_ops->erase_block(p_cfg->hw_ctx, target_addr) != 0)
    {
        callEndWrite(p_cfg);
        return STORAGE_BLOCK_IO;
    }

    /* 2. 第一阶段提交：写入数据与 CRC（此时 Commit Token 仍为全 0xFF） */
    for (uint32_t i = 0U; i < commit_offset; i += 8U)
    {
        if (p_cfg->hw_ops->program8(p_cfg->hw_ctx, target_addr + i, ByteOrder_ReadLE64(record + i)) != 0)
        {
            callEndWrite(p_cfg);
            return STORAGE_BLOCK_IO;
        }
    }

    if ((p_cfg->hw_ops->read(p_cfg->hw_ctx, target_addr, check, commit_offset) != 0) ||
        (memcmp(record, check, commit_offset) != 0))
    {
        callEndWrite(p_cfg);
        return STORAGE_BLOCK_IO;
    }

    /* 3. 第二阶段提交：写入 64-bit Commit Token 完成原子发布 */
    if (p_cfg->hw_ops->program8(p_cfg->hw_ctx,
                                target_addr + commit_offset,
                                ByteOrder_ReadLE64(record + commit_offset)) != 0)
    {
        callEndWrite(p_cfg);
        return STORAGE_BLOCK_IO;
    }

    if ((p_cfg->hw_ops->read(p_cfg->hw_ctx, target_addr, check, rec_len) != 0) ||
        (memcmp(record, check, rec_len) != 0))
    {
        callEndWrite(p_cfg);
        return STORAGE_BLOCK_IO;
    }

    callEndWrite(p_cfg);
    return STORAGE_BLOCK_OK;
}
