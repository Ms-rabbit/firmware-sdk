/*!
    \file       test_ota.cpp
    \brief      GoogleTest 单元测试：sdk::ota_protocol & sdk::boot_record
*/
#include <gtest/gtest.h>

#include "fake_flash_hw.hpp"
#include "plat/base/byte_order.h"
#include "sdk/ota/boot_record.h"
#include "sdk/ota/ota_protocol.h"

#include <cstring>

TEST(OtaProtocolTest, EnterAndInfoRoundTripAndRejections)
{
    const uint8_t uid[12] = {0x10U, 0x20U, 0x30U, 0x40U, 0x50U, 0x60U,
                             0x70U, 0x80U, 0x90U, 0xA0U, 0xB0U, 0xC0U};

    /* 1. Enter Request 构建与解析 */
    ota_frame_t req{};
    ota_build_enter_req(&req, 5U, 0xDEADBEEFU, uid, 42U);
    EXPECT_EQ(req.id, ota_can_id_req(5U, OTA_TOPIC_ENTER));
    EXPECT_EQ(req.len, 32U);
    EXPECT_TRUE(ota_is_enter_frame(req.id, 5U));
    EXPECT_FALSE(ota_is_enter_frame(req.id, 6U));

    ota_enter_req_t parsed{};
    ASSERT_TRUE(ota_parse_enter_req(req.id, req.data, req.len, 5U, &parsed));
    EXPECT_EQ(parsed.token, 0xDEADBEEFU);
    EXPECT_EQ(parsed.boot_counter, 42U);
    EXPECT_EQ(std::memcmp(parsed.device_uid, uid, 12U), 0);

    /* 拒绝：长度不对 / 0 token / 尾部保留字节非零 / 节点不匹配 */
    EXPECT_FALSE(ota_parse_enter_req(req.id, req.data, 16U, 5U, &parsed));
    EXPECT_FALSE(ota_parse_enter_req(req.id, req.data, req.len, 4U, &parsed));

    ota_frame_t bad_tail = req;
    bad_tail.data[28]    = 1U;
    EXPECT_FALSE(ota_parse_enter_req(bad_tail.id, bad_tail.data, bad_tail.len, 5U, &parsed));

    ota_frame_t zero_tok{};
    ota_build_enter_req(&zero_tok, 5U, 0U, uid, 42U);
    EXPECT_FALSE(ota_parse_enter_req(zero_tok.id, zero_tok.data, zero_tok.len, 5U, &parsed));

    /* 2. Enter Reply 构建 */
    ota_frame_t reply{};
    ota_build_enter_reply(&reply, 5U, parsed.echo_header, 42U, OTA_ENTER_STATUS_OK);
    EXPECT_EQ(reply.id, ota_can_id_resp(5U, OTA_RESP_TYPE_ENTER));
    EXPECT_EQ(reply.len, 16U);
    EXPECT_EQ(std::memcmp(reply.data, parsed.echo_header, 8U), 0);
    EXPECT_EQ(reply.data[8], OTA_TOPIC_ENTER);
    EXPECT_EQ(reply.data[9], OTA_ENTER_STATUS_OK);
    EXPECT_EQ(ByteOrder_ReadLE32(reply.data + 12U), 42U);

    /* 3. Info Request 解析与 Info Response 构建 */
    uint8_t info_req[8] = {1U, 0U, 0U, 0U, 0x78U, 0x56U, 0x34U, 0x12U};
    const uint32_t info_id = ota_can_id_req(5U, OTA_TOPIC_INFO);
    EXPECT_TRUE(ota_is_info_frame(info_id, 5U));

    uint32_t tok = 0U;
    uint8_t  echo[8]{};
    ASSERT_TRUE(ota_parse_info_req(info_id, info_req, 8U, 5U, &tok, echo));
    EXPECT_EQ(tok, 0x12345678U);
    EXPECT_EQ(std::memcmp(echo, info_req, 8U), 0);

    const ota_info_resp_params_t params{uid, 42U, 0x60000U, 1U};
    ota_frame_t                  info_resp{};
    ota_build_info_resp(&info_resp, 5U, echo, &params);
    EXPECT_EQ(info_resp.id, ota_can_id_resp(5U, OTA_RESP_TYPE_INFO));
    EXPECT_EQ(info_resp.len, 32U);
    EXPECT_EQ(std::memcmp(info_resp.data + 8U, uid, 12U), 0);
    EXPECT_EQ(ByteOrder_ReadLE32(info_resp.data + 20U), 42U);
    EXPECT_EQ(ByteOrder_ReadLE32(info_resp.data + 24U), 0x60000U);
    EXPECT_EQ(info_resp.data[28], 1U);
    EXPECT_EQ(info_resp.data[29], OTA_INFO_PROTOCOL_VERSION);
}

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
