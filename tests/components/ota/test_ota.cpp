/*!
    \file       test_ota.cpp
    \brief      GoogleTest 单元测试：sdk::boot_record
*/
#include <gtest/gtest.h>

#include "fake_flash_hw.hpp"
#include "sdk/ota/boot_record.h"

#include <cstring>

TEST(BootRecordTest, RequestedTrialRollbackAndConfirmLifecycle)
{
    test::FakeFlashHw        flash(0x08070000U, 8192U, 4096U);
    const BootRecord_Store_t store =
        BootRecord_MakeStore(&test::FakeFlashHw::kOps, &flash, 0x08070000U, 4096U);

    /* 空白 Flash 读取返回 false */
    BootRecord_t rec{};
    EXPECT_FALSE(BootRecord_Read(&store, &rec));

    /* 1. 写入 REQUESTED 并模拟 3 次未确认启动直至 ROLLED_BACK */
    BootRecord_t init_rec{};
    init_rec.state        = BOOT_RECORD_STATE_REQUESTED;
    init_rec.image_length = 123456U;
    for (uint8_t i = 0U; i < 32U; ++i)
    {
        init_rec.sha256[i] = static_cast<uint8_t>(0xA0U + i);
    }
    ASSERT_TRUE(BootRecord_Write(&store, &init_rec));

    bool allow = false;
    for (uint32_t attempt = 1U; attempt <= BOOT_RECORD_MAX_ATTEMPTS; ++attempt)
    {
        ASSERT_TRUE(BootRecord_AdvanceTrial(&store, &rec, &allow));
        EXPECT_TRUE(allow);
        EXPECT_EQ(rec.state, BOOT_RECORD_STATE_TRIAL);
        EXPECT_EQ(rec.attempt_count, attempt);
        EXPECT_EQ(rec.image_length, 123456U);
        EXPECT_EQ(std::memcmp(rec.sha256, init_rec.sha256, 32U), 0);
    }

    /* 第 4 次启动：超限触发 ROLLED_BACK 并禁止引导 */
    ASSERT_TRUE(BootRecord_AdvanceTrial(&store, &rec, &allow));
    EXPECT_FALSE(allow);
    EXPECT_EQ(rec.state, BOOT_RECORD_STATE_ROLLED_BACK);

    /* 已回滚状态拒绝 Confirm 且再次 Advance 依旧禁止引导 */
    EXPECT_FALSE(BootRecord_Confirm(&store));
    ASSERT_TRUE(BootRecord_AdvanceTrial(&store, &rec, &allow));
    EXPECT_FALSE(allow);
    EXPECT_EQ(rec.state, BOOT_RECORD_STATE_ROLLED_BACK);

    /* 2. 重新写入 REQUESTED -> 试跑 1 次 -> App 确认 CONFIRMED */
    ASSERT_TRUE(BootRecord_Write(&store, &init_rec));
    ASSERT_TRUE(BootRecord_AdvanceTrial(&store, &rec, &allow));
    EXPECT_TRUE(allow);
    EXPECT_EQ(rec.state, BOOT_RECORD_STATE_TRIAL);

    ASSERT_TRUE(BootRecord_Confirm(&store));
    EXPECT_TRUE(BootRecord_Confirm(&store)); /* 幂等确认 */

    ASSERT_TRUE(BootRecord_AdvanceTrial(&store, &rec, &allow));
    EXPECT_TRUE(allow);
    EXPECT_EQ(rec.state, BOOT_RECORD_STATE_CONFIRMED);
}

TEST(BootRecordTest, PingPongRecoveryAndInvalidStateFailClosed)
{
    test::FakeFlashHw        flash(0x08070000U, 8192U, 4096U);
    const BootRecord_Store_t store =
        BootRecord_MakeStore(&test::FakeFlashHw::kOps, &flash, 0x08070000U, 4096U);

    BootRecord_t rec{};
    rec.state        = BOOT_RECORD_STATE_REQUESTED;
    rec.image_length = 4096U;
    ASSERT_TRUE(BootRecord_Write(&store, &rec));

    /* 推进到 TRIAL (写入对侧 Slot 1)，然后篡改 Slot 1，验证回退到 Slot 0 的 REQUESTED */
    BootRecord_t out{};
    bool         allow = false;
    ASSERT_TRUE(BootRecord_AdvanceTrial(&store, &out, &allow));
    EXPECT_EQ(out.state, BOOT_RECORD_STATE_TRIAL);

    flash.corruptByte(0x08071000U + 16U, 0xFFU); /* 破坏 Slot 1 载荷 CRC */
    ASSERT_TRUE(BootRecord_Read(&store, &out));
    EXPECT_EQ(out.state, BOOT_RECORD_STATE_REQUESTED);

    /* 非法状态必须 fail-closed */
    BootRecord_t bad{};
    bad.state = static_cast<BootRecord_State_t>(99);
    ASSERT_TRUE(BootRecord_Write(&store, &bad));
    allow = true;
    EXPECT_FALSE(BootRecord_AdvanceTrial(&store, &out, &allow));
    EXPECT_FALSE(allow);
}
