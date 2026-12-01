/*!
    \file       test_storage.cpp
    \brief      GoogleTest 单元测试：plat::storage (StorageBlock & StorageJournal)
*/
#include <gtest/gtest.h>

#include "fake_flash_hw.hpp"
#include "plat/base/byte_order.h"
#include "plat/base/crc32.h"
#include "plat/storage/storage_block.h"
#include "plat/storage/storage_journal.h"

#include <cstring>

namespace {

StorageBlock_Config_t makeBlockCfg(test::FakeFlashHw& flash, uint16_t payload_size = 4U)
{
    StorageBlock_Config_t cfg{};
    cfg.hw_ops       = &test::FakeFlashHw::kOps;
    cfg.hw_ctx       = &flash;
    cfg.base_addr    = flash.base_addr;
    cfg.block_size   = 4096U;
    cfg.magic        = STORAGE_BLOCK_MAGIC_DEFAULT;
    cfg.commit_token = STORAGE_BLOCK_COMMIT_DEFAULT;
    cfg.payload_size = payload_size;
    return cfg;
}

StorageJournal_Config_t makeJournalCfg(test::FakeFlashHw& flash, uint32_t total_size = 2048U)
{
    StorageJournal_Config_t cfg{};
    cfg.hw_ops        = &test::FakeFlashHw::kOps;
    cfg.hw_ctx        = &flash;
    cfg.base_addr     = flash.base_addr + 8192U;
    cfg.total_size    = total_size;
    cfg.magic         = STORAGE_JOURNAL_MAGIC_DEFAULT;
    cfg.commit_marker = STORAGE_JOURNAL_COMMIT_DEFAULT;
    return cfg;
}

} // namespace

/* =========================================================================
 * 1. StorageBlock (Ping-Pong A/B) 测试
 * ========================================================================= */
TEST(StorageBlockTest, EmptyFirstWriteDedupAndPingPongRotation)
{
    test::FakeFlashHw           flash{};
    const StorageBlock_Config_t cfg = makeBlockCfg(flash);
    StorageBlock_Snapshot_t     snap{};

    EXPECT_EQ(StorageBlock_Read(&cfg, &snap), STORAGE_BLOCK_EMPTY);
    EXPECT_EQ(flash.read_session_depth, 0);

    const uint8_t p4[4] = {4U, 0U, 0U, 0U};
    EXPECT_EQ(StorageBlock_Write(&cfg, p4), STORAGE_BLOCK_OK);
    EXPECT_EQ(flash.erase_count, 1U);
    EXPECT_EQ(flash.write_session_depth, 0);

    EXPECT_EQ(StorageBlock_Read(&cfg, &snap), STORAGE_BLOCK_OK);
    EXPECT_EQ(snap.payload[0], 4U);
    EXPECT_EQ(snap.payload_len, 4U);
    EXPECT_EQ(snap.generation, 1U);

    /* 相同内容二次写入自动去重，不擦除 Flash */
    EXPECT_EQ(StorageBlock_Write(&cfg, p4), STORAGE_BLOCK_OK);
    EXPECT_EQ(flash.erase_count, 1U);

    /* 写入新值 -> Ping-Pong 轮转至对侧槽位 */
    const uint8_t p5[4] = {5U, 0U, 0U, 0U};
    EXPECT_EQ(StorageBlock_Write(&cfg, p5), STORAGE_BLOCK_OK);
    EXPECT_EQ(flash.erase_count, 2U);
    EXPECT_EQ(StorageBlock_Read(&cfg, &snap), STORAGE_BLOCK_OK);
    EXPECT_EQ(snap.payload[0], 5U);
    EXPECT_EQ(snap.generation, 2U);

    /* 再写回另一值 -> 切回 Slot 0 */
    const uint8_t p6[4] = {6U, 0U, 0U, 0U};
    EXPECT_EQ(StorageBlock_Write(&cfg, p6), STORAGE_BLOCK_OK);
    EXPECT_EQ(StorageBlock_Read(&cfg, &snap), STORAGE_BLOCK_OK);
    EXPECT_EQ(snap.payload[0], 6U);
    EXPECT_EQ(snap.generation, 3U);
}

TEST(StorageBlockTest, PowerCutBeforeCommitTokenRollsBackSafely)
{
    test::FakeFlashHw           flash{};
    const StorageBlock_Config_t cfg = makeBlockCfg(flash);

    const uint8_t p3[4] = {3U, 0U, 0U, 0U};
    ASSERT_EQ(StorageBlock_Write(&cfg, p3), STORAGE_BLOCK_OK);

    /* 模拟向 Slot 1 写 Generation=2, Node=7 时，写完前 24B 即掉电（未写 Commit Token） */
    const uint32_t slot1_addr = cfg.base_addr + cfg.block_size;
    uint8_t        half[32]{};
    ByteOrder_WriteLE32(half, STORAGE_BLOCK_MAGIC_DEFAULT);
    half[4] = 1U;
    ByteOrder_WriteLE16(half + 6U, 32U);
    ByteOrder_WriteLE32(half + 8U, 2U);
    half[12] = 7U;
    ByteOrder_WriteLE32(half + 16U, Crc32_Compute(half, 16U));
    std::memset(half + 24U, 0xFF, 8U);
    flash.rawWrite(slot1_addr, half, 32U);

    StorageBlock_Snapshot_t snap{};
    EXPECT_EQ(StorageBlock_Read(&cfg, &snap), STORAGE_BLOCK_OK);
    EXPECT_EQ(snap.payload[0], 3U);
    EXPECT_EQ(snap.generation, 1U);
}

TEST(StorageBlockTest, DetectsCrcCorruptionAndSameGenerationConflict)
{
    test::FakeFlashHw           flash{};
    const StorageBlock_Config_t cfg = makeBlockCfg(flash);
    StorageBlock_Snapshot_t     snap{};

    const uint8_t p2[4] = {2U, 0U, 0U, 0U};
    ASSERT_EQ(StorageBlock_Write(&cfg, p2), STORAGE_BLOCK_OK);

    /* 单字节翻转破坏唯一副本 -> CORRUPT */
    flash.corruptByte(cfg.base_addr + 12U, 0x01U);
    EXPECT_EQ(StorageBlock_Read(&cfg, &snap), STORAGE_BLOCK_CORRUPT);

    /* 制造双槽同代 (generation=1) 但载荷不同的冲突 -> CORRUPT */
    flash.reset();
    ASSERT_EQ(StorageBlock_Write(&cfg, p2), STORAGE_BLOCK_OK);
    uint8_t conflicting[32]{};
    ByteOrder_WriteLE32(conflicting, STORAGE_BLOCK_MAGIC_DEFAULT);
    conflicting[4] = 1U;
    ByteOrder_WriteLE16(conflicting + 6U, 32U);
    ByteOrder_WriteLE32(conflicting + 8U, 1U); /* 同代次 generation = 1 */
    conflicting[12] = 9U;
    ByteOrder_WriteLE32(conflicting + 16U, Crc32_Compute(conflicting, 16U));
    ByteOrder_WriteLE64(conflicting + 24U, STORAGE_BLOCK_COMMIT_DEFAULT);
    flash.rawWrite(cfg.base_addr + cfg.block_size, conflicting, 32U);

    EXPECT_EQ(StorageBlock_Read(&cfg, &snap), STORAGE_BLOCK_CORRUPT);
}

TEST(StorageBlockTest, VariablePayload52BytesAndInvalidBounds)
{
    test::FakeFlashHw       flash{};
    StorageBlock_Snapshot_t snap{};

    /* 非法超限载荷 / 空操作表 */
    StorageBlock_Config_t bad = makeBlockCfg(flash, STORAGE_BLOCK_PAYLOAD_MAX + 1U);
    uint8_t               dummy[STORAGE_BLOCK_PAYLOAD_MAX + 1U]{};
    EXPECT_EQ(StorageBlock_Read(&bad, &snap), STORAGE_BLOCK_INVALID);
    EXPECT_EQ(StorageBlock_Write(&bad, dummy), STORAGE_BLOCK_INVALID);

    bad.payload_size = 4U;
    bad.hw_ops       = nullptr;
    EXPECT_EQ(StorageBlock_Read(&bad, &snap), STORAGE_BLOCK_INVALID);

    /* 52 字节变长载荷（模拟 boot_record_t） */
    StorageBlock_Config_t cfg52 = makeBlockCfg(flash, 52U);
    cfg52.magic                 = 0x31435242U;
    cfg52.commit_token          = 0x314352424F4B4159ULL;

    uint8_t a[52]{};
    uint8_t b[52]{};
    for (uint8_t i = 0U; i < 52U; ++i)
    {
        a[i] = static_cast<uint8_t>(i + 1U);
        b[i] = static_cast<uint8_t>(0xA0U + i);
    }

    ASSERT_EQ(StorageBlock_Write(&cfg52, a), STORAGE_BLOCK_OK);
    ASSERT_EQ(StorageBlock_Read(&cfg52, &snap), STORAGE_BLOCK_OK);
    EXPECT_EQ(snap.payload_len, 52U);
    EXPECT_EQ(snap.generation, 1U);
    EXPECT_EQ(std::memcmp(snap.payload, a, 52U), 0);

    ASSERT_EQ(StorageBlock_Write(&cfg52, b), STORAGE_BLOCK_OK);
    ASSERT_EQ(StorageBlock_Read(&cfg52, &snap), STORAGE_BLOCK_OK);
    EXPECT_EQ(snap.generation, 2U);
    EXPECT_EQ(std::memcmp(snap.payload, b, 52U), 0);
}

TEST(StorageBlockTest, IoErrorsPropagateAndCloseWriteSession)
{
    test::FakeFlashHw           flash{};
    const StorageBlock_Config_t cfg   = makeBlockCfg(flash);
    const uint8_t               p1[4] = {1U, 0U, 0U, 0U};

    flash.fail_next_erase = true;
    EXPECT_EQ(StorageBlock_Write(&cfg, p1), STORAGE_BLOCK_IO);
    EXPECT_EQ(flash.write_session_depth, 0);

    flash.fail_next_program = true;
    EXPECT_EQ(StorageBlock_Write(&cfg, p1), STORAGE_BLOCK_IO);
    EXPECT_EQ(flash.write_session_depth, 0);
}

/* =========================================================================
 * 2. StorageJournal (环形追加单调日志) 测试
 * ========================================================================= */
TEST(StorageJournalTest, FormatAdvanceAndFullSectorRollover)
{
    test::FakeFlashHw             flash{0x0807D000U, 12288U, 2048U};
    const StorageJournal_Config_t cfg = makeJournalCfg(flash, 2048U); /* 2048 / 32 = 64 槽 */

    uint32_t count = 99U;
    EXPECT_EQ(StorageJournal_ReadCurrent(&cfg, &count), STORAGE_JOURNAL_UNINITIALIZED);
    EXPECT_EQ(flash.read_session_depth, 0);

    ASSERT_EQ(StorageJournal_Format(&cfg), STORAGE_JOURNAL_OK);
    EXPECT_EQ(flash.erase_count, 1U);
    ASSERT_EQ(StorageJournal_ReadCurrent(&cfg, &count), STORAGE_JOURNAL_OK);
    EXPECT_EQ(count, 0U);

    /* 顺序追加 1..63 填满第 1 轮全部 64 个槽位（期间零擦除） */
    for (uint32_t expected = 1U; expected <= 63U; ++expected)
    {
        uint32_t new_c = 0U;
        ASSERT_EQ(StorageJournal_Advance(&cfg, &new_c), STORAGE_JOURNAL_OK);
        EXPECT_EQ(new_c, expected);
    }
    EXPECT_EQ(flash.erase_count, 1U);

    /* 第 64 次推进触发满扇区擦除并轮转写入 Slot 0 */
    uint32_t rolled = 0U;
    ASSERT_EQ(StorageJournal_Advance(&cfg, &rolled), STORAGE_JOURNAL_OK);
    EXPECT_EQ(rolled, 64U);
    EXPECT_EQ(flash.erase_count, 2U);
    ASSERT_EQ(StorageJournal_ReadCurrent(&cfg, &count), STORAGE_JOURNAL_OK);
    EXPECT_EQ(count, 64U);

    /* 轮转后继续递增至 65（写入 Slot 1，不触发擦除） */
    ASSERT_EQ(StorageJournal_Advance(&cfg, &rolled), STORAGE_JOURNAL_OK);
    EXPECT_EQ(rolled, 65U);
    EXPECT_EQ(flash.erase_count, 2U);
    EXPECT_EQ(flash.write_session_depth, 0);
}

TEST(StorageJournalTest, DetectsTailDirtHalfWriteAndNonMonotonicGap)
{
    test::FakeFlashHw             flash{0x0807D000U, 12288U, 2048U};
    const StorageJournal_Config_t cfg = makeJournalCfg(flash, 2048U);

    ASSERT_EQ(StorageJournal_Format(&cfg), STORAGE_JOURNAL_OK);
    uint32_t c = 0U;
    ASSERT_EQ(StorageJournal_Advance(&cfg, &c), STORAGE_JOURNAL_OK);

    /* 1. 空白区后出现意外脏字节 -> CORRUPT */
    flash.corruptByte(cfg.base_addr + (10U * 32U), 0x80U);
    EXPECT_EQ(StorageJournal_ReadCurrent(&cfg, &c), STORAGE_JOURNAL_CORRUPT);

    /* 2. Slot 2 出现跳号记录 (期望 2，强行写入合法格式的 5) -> CORRUPT */
    ASSERT_EQ(StorageJournal_Format(&cfg), STORAGE_JOURNAL_OK);
    ASSERT_EQ(StorageJournal_Advance(&cfg, &c), STORAGE_JOURNAL_OK);
    uint8_t gap_rec[32]{};
    ByteOrder_WriteLE32(gap_rec, STORAGE_JOURNAL_MAGIC_DEFAULT);
    ByteOrder_WriteLE32(gap_rec + 4U, 5U);
    ByteOrder_WriteLE32(gap_rec + 8U, 5U);
    ByteOrder_WriteLE32(gap_rec + 16U, Crc32_Compute(gap_rec, 16U));
    ByteOrder_WriteLE64(gap_rec + 24U, STORAGE_JOURNAL_COMMIT_DEFAULT);
    flash.rawWrite(cfg.base_addr + (2U * 32U), gap_rec, 32U);
    EXPECT_EQ(StorageJournal_ReadCurrent(&cfg, &c), STORAGE_JOURNAL_CORRUPT);
}

TEST(StorageJournalTest, HandlesExhaustedAndInvalidGeometry)
{
    test::FakeFlashHw             flash{0x0807D000U, 12288U, 2048U};
    const StorageJournal_Config_t cfg = makeJournalCfg(flash, 2048U);

    /* 预置一条 count = UINT32_MAX 的合法记录 -> Advance 返回 EXHAUSTED */
    uint8_t max_rec[32]{};
    ByteOrder_WriteLE32(max_rec, STORAGE_JOURNAL_MAGIC_DEFAULT);
    ByteOrder_WriteLE32(max_rec + 4U, UINT32_MAX);
    ByteOrder_WriteLE32(max_rec + 8U, UINT32_MAX);
    ByteOrder_WriteLE32(max_rec + 16U, Crc32_Compute(max_rec, 16U));
    ByteOrder_WriteLE64(max_rec + 24U, STORAGE_JOURNAL_COMMIT_DEFAULT);
    flash.rawWrite(cfg.base_addr, max_rec, 32U);

    uint32_t out = 0U;
    ASSERT_EQ(StorageJournal_ReadCurrent(&cfg, &out), STORAGE_JOURNAL_OK);
    EXPECT_EQ(out, UINT32_MAX);
    EXPECT_EQ(StorageJournal_Advance(&cfg, &out), STORAGE_JOURNAL_EXHAUSTED);

    /* 非法几何配置 (非 32B 倍数 / 空指针) -> INVALID */
    StorageJournal_Config_t bad = makeJournalCfg(flash, 100U);
    EXPECT_EQ(StorageJournal_ReadCurrent(&bad, &out), STORAGE_JOURNAL_INVALID);
    EXPECT_EQ(StorageJournal_Format(&bad), STORAGE_JOURNAL_INVALID);
    EXPECT_EQ(StorageJournal_ReadCurrent(&cfg, nullptr), STORAGE_JOURNAL_INVALID);
}
