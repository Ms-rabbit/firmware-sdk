/*!
    \file       boot_record.c
    \brief      跨板卡 OTA 试运行状态机与双副本持久化实现 (纯 C11)
*/
#include "sdk/ota/boot_record.h"
#include "plat/base/byte_order.h"
#include <string.h>

static StorageBlock_Config_t bootRecordEffectiveCfg(const BootRecord_Store_t *p_store)
{
    StorageBlock_Config_t cfg = p_store->block_cfg;
    if (cfg.magic == 0U)
    {
        cfg.magic = BOOT_RECORD_MAGIC_DEFAULT;
    }
    if (cfg.commit_token == 0U)
    {
        cfg.commit_token = BOOT_RECORD_COMMIT_DEFAULT;
    }
    cfg.payload_size = (uint16_t)BOOT_RECORD_WIRE_SIZE;
    return cfg;
}

static void bootRecordSerialize(const BootRecord_t *p_rec, uint8_t out_buf[BOOT_RECORD_WIRE_SIZE])
{
    ByteOrder_WriteLE32(out_buf + 0U, (uint32_t)p_rec->state);
    ByteOrder_WriteLE32(out_buf + 4U, p_rec->attempt_count);
    ByteOrder_WriteLE32(out_buf + 8U, p_rec->image_length);
    memcpy(out_buf + 12U, p_rec->sha256, 32U);
}

static void bootRecordDeserialize(const uint8_t in_buf[BOOT_RECORD_WIRE_SIZE], BootRecord_t *p_rec)
{
    p_rec->state         = (BootRecord_State_t)ByteOrder_ReadLE32(in_buf + 0U);
    p_rec->attempt_count = ByteOrder_ReadLE32(in_buf + 4U);
    p_rec->image_length  = ByteOrder_ReadLE32(in_buf + 8U);
    memcpy(p_rec->sha256, in_buf + 12U, 32U);
}

bool BootRecord_Read(const BootRecord_Store_t *p_store, BootRecord_t *p_out_record)
{
    if ((p_store == NULL) || (p_out_record == NULL))
    {
        return false;
    }

    const StorageBlock_Config_t cfg = bootRecordEffectiveCfg(p_store);
    StorageBlock_Snapshot_t     snap;
    memset(&snap, 0, sizeof(snap));

    if (StorageBlock_Read(&cfg, &snap) != STORAGE_BLOCK_OK)
    {
        return false;
    }
    if (snap.payload_len != (uint16_t)BOOT_RECORD_WIRE_SIZE)
    {
        return false;
    }

    bootRecordDeserialize(snap.payload, p_out_record);
    return true;
}

bool BootRecord_Write(const BootRecord_Store_t *p_store, const BootRecord_t *p_in_record)
{
    if ((p_store == NULL) || (p_in_record == NULL))
    {
        return false;
    }

    const StorageBlock_Config_t cfg = bootRecordEffectiveCfg(p_store);
    uint8_t                     payload[BOOT_RECORD_WIRE_SIZE];
    bootRecordSerialize(p_in_record, payload);

    return (StorageBlock_Write(&cfg, payload) == STORAGE_BLOCK_OK);
}

bool BootRecord_AdvanceTrial(const BootRecord_Store_t *p_store,
                             BootRecord_t             *p_out_record,
                             bool                     *p_out_allow_boot)
{
    if ((p_store == NULL) || (p_out_record == NULL) || (p_out_allow_boot == NULL))
    {
        return false;
    }

    *p_out_allow_boot = false;
    BootRecord_t record;
    memset(&record, 0, sizeof(record));

    if (!BootRecord_Read(p_store, &record))
    {
        return false;
    }

    const uint32_t max_attempts =
        (p_store->max_attempts != 0U) ? p_store->max_attempts : BOOT_RECORD_MAX_ATTEMPTS;

    switch (record.state)
    {
        case BOOT_RECORD_STATE_REQUESTED:
            record.state         = BOOT_RECORD_STATE_TRIAL;
            record.attempt_count = 1U;
            if (!BootRecord_Write(p_store, &record))
            {
                return false;
            }
            *p_out_allow_boot = true;
            *p_out_record     = record;
            return true;

        case BOOT_RECORD_STATE_TRIAL:
            if (record.attempt_count < max_attempts)
            {
                record.attempt_count++;
                if (!BootRecord_Write(p_store, &record))
                {
                    return false;
                }
                *p_out_allow_boot = true;
                *p_out_record     = record;
                return true;
            }
            record.state = BOOT_RECORD_STATE_ROLLED_BACK;
            (void)BootRecord_Write(p_store, &record);
            *p_out_allow_boot = false;
            *p_out_record     = record;
            return true;

        case BOOT_RECORD_STATE_CONFIRMED:
            *p_out_allow_boot = true;
            *p_out_record     = record;
            return true;

        case BOOT_RECORD_STATE_ROLLED_BACK:
            *p_out_allow_boot = false;
            *p_out_record     = record;
            return true;

        case BOOT_RECORD_STATE_INVALID:
        default:
            *p_out_allow_boot = false;
            *p_out_record     = record;
            return false;
    }
}

bool BootRecord_Confirm(const BootRecord_Store_t *p_store)
{
    if (p_store == NULL)
    {
        return false;
    }

    BootRecord_t record;
    memset(&record, 0, sizeof(record));
    if (!BootRecord_Read(p_store, &record))
    {
        return false;
    }

    if (record.state == BOOT_RECORD_STATE_CONFIRMED)
    {
        return true;
    }
    if (record.state == BOOT_RECORD_STATE_TRIAL)
    {
        record.state = BOOT_RECORD_STATE_CONFIRMED;
        return BootRecord_Write(p_store, &record);
    }
    return false;
}
