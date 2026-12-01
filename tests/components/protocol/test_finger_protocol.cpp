/*!
    \file       test_finger_protocol.cpp
    \brief      GoogleTest 单元测试：sdk::finger_protocol (20 种报文编解码 + 门禁校验矩阵)
*/
#include <gtest/gtest.h>

#include "plat/base/byte_order.h"
#include "sdk/protocol/finger_protocol.h"

#include <cstring>

namespace {

fp_message_t makeMsg(fp_message_type_t type,
                     uint8_t           prio,
                     uint8_t           cls,
                     uint8_t           src,
                     uint8_t           dst,
                     uint8_t           topic,
                     uint8_t           flags = FP_FLAG_NONE)
{
    fp_message_t m{};
    m.type           = type;
    m.id.priority    = prio;
    m.id.class_id    = cls;
    m.id.source      = src;
    m.id.destination = dst;
    m.id.topic       = topic;
    m.flags          = flags;
    m.sequence       = 0x1234U;
    m.session_id     = 0x55667788U;
    return m;
}

} // namespace

TEST(FingerProtocolTest, IdAndDlcConversionsAndBoundaryRejections)
{
    fp_id_t in{5U, 4U, 12U, 126U, 0xA5U};
    uint32_t id = 0U;
    ASSERT_EQ(fp_id_encode(&in, &id), FP_OK);

    fp_id_t out{};
    ASSERT_EQ(fp_id_decode(id, &out), FP_OK);
    EXPECT_EQ(out.priority, 5U);
    EXPECT_EQ(out.class_id, 4U);
    EXPECT_EQ(out.source, 12U);
    EXPECT_EQ(out.destination, 126U);
    EXPECT_EQ(out.topic, 0xA5U);

    EXPECT_EQ(fp_id_decode(0x20000000U, &out), FP_ARGUMENT);

    fp_id_t bad_src = in;
    bad_src.source  = FP_BROADCAST;
    EXPECT_EQ(fp_id_encode(&bad_src, &id), FP_ADDRESS);

    uint8_t dlc = 0U;
    uint8_t len = 0U;
    EXPECT_EQ(fp_len_to_dlc(64U, &dlc), FP_OK);
    EXPECT_EQ(dlc, 15U);
    EXPECT_EQ(fp_dlc_to_len(15U, &len), FP_OK);
    EXPECT_EQ(len, 64U);
    EXPECT_EQ(fp_len_to_dlc(13U, &dlc), FP_LENGTH);
    EXPECT_EQ(fp_dlc_to_len(16U, &len), FP_LENGTH);
}

TEST(FingerProtocolTest, AllTwentyMessageTypesRoundTripEncodeDecode)
{
    constexpr uint8_t kNode = 4U;

    auto verifyRoundTrip = [](const fp_message_t& tx, uint8_t rx_node) -> fp_message_t {
        fp_frame_t frame{};
        EXPECT_EQ(fp_encode(&tx, &frame), FP_OK) << "encode failed for type=" << static_cast<int>(tx.type);
        fp_message_t rx{};
        fp_rx_info_t info{};
        EXPECT_EQ(fp_decode(&frame, rx_node, &rx, &info), FP_OK)
            << "decode failed for type=" << static_cast<int>(tx.type);
        EXPECT_EQ(rx.type, tx.type);
        EXPECT_EQ(rx.flags, tx.flags);
        EXPECT_EQ(rx.sequence, tx.sequence);
        EXPECT_EQ(rx.session_id, tx.session_id);
        return rx;
    };

    /* 1. FP_STOP_LATCH (广播) */
    {
        auto m = makeMsg(FP_STOP_LATCH, 0U, 0U, 0U, FP_BROADCAST, 1U);
        m.payload.stop_latch = {1U, 2U};
        const auto rx = verifyRoundTrip(m, kNode);
        EXPECT_EQ(rx.payload.stop_latch.reason, 2U);
    }
    /* 2. FP_FAULT_EVENT */
    {
        auto m = makeMsg(FP_FAULT_EVENT, 1U, 0U, kNode, 0U, 2U);
        m.payload.fault_event = {0x05U, 999U, FP_STATE_FAULT, 0U, 0x0102U};
        const auto rx = verifyRoundTrip(m, FP_NODE_HOST);
        EXPECT_EQ(rx.payload.fault_event.fault_bits, 0x05U);
    }
    /* 3. FP_STOP_STATUS */
    {
        auto m = makeMsg(FP_STOP_STATUS, 2U, 0U, kNode, 0U, 3U);
        m.payload.stop_status = {FP_STATE_STOPPED, 1U, 77U, 12345U};
        const auto rx = verifyRoundTrip(m, FP_NODE_HOST);
        EXPECT_EQ(rx.payload.stop_status.stop_sequence, 77U);
    }
    /* 4. FP_SETPOINT (位置模式带负角度) */
    {
        auto m = makeMsg(FP_SETPOINT, 2U, 1U, 0U, kNode, 1U);
        m.payload.setpoint = {0U, FP_MODE_POSITION, 200U, -450000, 0, 0, 1000U, 500000U};
        const auto rx = verifyRoundTrip(m, kNode);
        EXPECT_EQ(rx.payload.setpoint.position_urad, -450000);
    }
    /* 5. FP_MOTOR_FEEDBACK (含负电流/负温度) */
    {
        auto m = makeMsg(FP_MOTOR_FEEDBACK, 2U, 1U, kNode, 0U, 2U);
        m.payload.motor_feedback = {0U, FP_STATE_ENABLED, 0x7FU, 1000U, -100, -200, -300, -400, -250, 9U, 0U, 50U, 1U, 2U};
        const auto rx = verifyRoundTrip(m, FP_NODE_HOST);
        EXPECT_EQ(rx.payload.motor_feedback.temperature_cdegC, -250);
        EXPECT_EQ(rx.payload.motor_feedback.current_mA, -300);
    }
    /* 6. FP_HEARTBEAT */
    {
        auto m = makeMsg(FP_HEARTBEAT, 3U, 2U, kNode, 0U, 1U);
        m.payload.heartbeat = {FP_STATE_STANDBY, 1U, 5000U, 12U, 0U};
        const auto rx = verifyRoundTrip(m, FP_NODE_HOST);
        EXPECT_EQ(rx.payload.heartbeat.boot_counter, 12U);
    }
    /* 7. FP_DEVICE_INFO_REQ */
    {
        auto m = makeMsg(FP_DEVICE_INFO_REQ, 3U, 2U, 0U, kNode, 2U);
        (void)verifyRoundTrip(m, kNode);
    }
    /* 8. FP_DEVICE_INFO_RESP */
    {
        auto m = makeMsg(FP_DEVICE_INFO_RESP, 3U, 2U, kNode, 0U, 3U, FP_FLAG_RESPONSE_FINAL);
        m.payload.device_info_resp.protocol_minor  = 0U;
        m.payload.device_info_resp.capabilities    = 0x0FU;
        m.payload.device_info_resp.max_setpoint_hz = 1000U;
        m.payload.device_info_resp.motor_count     = 1U;
        m.payload.device_info_resp.boot_counter    = 88U;
        const auto rx = verifyRoundTrip(m, FP_NODE_HOST);
        EXPECT_EQ(rx.payload.device_info_resp.boot_counter, 88U);
    }
    /* 9. FP_SESSION_OPEN */
    {
        auto m = makeMsg(FP_SESSION_OPEN, 3U, 2U, 0U, kNode, 4U);
        m.payload.session_open = {88U, 0xCAFEBABEU};
        const auto rx = verifyRoundTrip(m, kNode);
        EXPECT_EQ(rx.payload.session_open.nonce, 0xCAFEBABEU);
    }
    /* 10. FP_SESSION_RESP */
    {
        auto m = makeMsg(FP_SESSION_RESP, 3U, 2U, kNode, 0U, 5U, FP_FLAG_RESPONSE_FINAL);
        m.payload.session_resp = {FP_RESULT_OK, 0xCAFEBABEU};
        const auto rx = verifyRoundTrip(m, FP_NODE_HOST);
        EXPECT_EQ(rx.payload.session_resp.nonce, 0xCAFEBABEU);
    }
    /* 11. FP_STATE_COMMAND */
    {
        auto m = makeMsg(FP_STATE_COMMAND, 3U, 2U, 0U, kNode, 6U);
        m.payload.state_command = {FP_OP_ENTER_MAINTENANCE, FP_CHANNEL_ALL};
        const auto rx = verifyRoundTrip(m, kNode);
        EXPECT_EQ(rx.payload.state_command.operation, FP_OP_ENTER_MAINTENANCE);
    }
    /* 12. FP_COMMAND_RESULT (ACCEPTED 中间应答 flags = FP_FLAG_RESPONSE) */
    {
        auto m = makeMsg(FP_COMMAND_RESULT, 3U, 2U, kNode, 0U, 7U, FP_FLAG_RESPONSE);
        m.payload.command_result = {FP_OP_ENABLE, 0U, FP_RESULT_ACCEPTED, FP_STATE_STANDBY, 0U, 999U};
        const auto rx = verifyRoundTrip(m, FP_NODE_HOST);
        EXPECT_EQ(rx.payload.command_result.result, FP_RESULT_ACCEPTED);
    }
    /* 13. FP_ANGLE_SAMPLE */
    {
        auto m = makeMsg(FP_ANGLE_SAMPLE, 4U, 3U, kNode, 0U, 1U);
        m.payload.angle_sample = {0U, 0x03U, 1U, 1000U, 32768U, -523599, 10U};
        const auto rx = verifyRoundTrip(m, FP_NODE_HOST);
        EXPECT_EQ(rx.payload.angle_sample.joint_angle_urad, -523599);
    }
    /* 14. FP_STRAIN_SAMPLE */
    {
        auto m = makeMsg(FP_STRAIN_SAMPLE, 4U, 3U, kNode, 0U, 2U);
        m.payload.strain_sample = {0U, 0x0FU, 2U, 1000U, 2048, -500, -123, 2500, 0U, 20U};
        const auto rx = verifyRoundTrip(m, FP_NODE_HOST);
        EXPECT_EQ(rx.payload.strain_sample.strain_nstrain, -500);
    }
    /* 15. FP_TACTILE_BLOCK */
    {
        auto m = makeMsg(FP_TACTILE_BLOCK, 4U, 3U, kNode, 0U, 3U);
        m.payload.tactile_block.array_channel = 0U;
        m.payload.tactile_block.format        = FP_TACTILE_FORMAT_MN;
        m.payload.tactile_block.count         = 3U;
        m.payload.tactile_block.valid_mask    = 0x07U;
        m.payload.tactile_block.samples_mN[0] = 10U;
        m.payload.tactile_block.samples_mN[1] = 20U;
        m.payload.tactile_block.samples_mN[2] = 30U;
        const auto rx = verifyRoundTrip(m, FP_NODE_HOST);
        EXPECT_EQ(rx.payload.tactile_block.samples_mN[2], 30U);
    }
    /* 16. FP_READ_REQ */
    {
        auto m = makeMsg(FP_READ_REQ, 5U, 4U, 0U, kNode, 1U);
        m.payload.read_req = {0x2010U, 0U};
        const auto rx = verifyRoundTrip(m, kNode);
        EXPECT_EQ(rx.payload.read_req.index, 0x2010U);
    }
    /* 17. FP_WRITE_REQ (float32 正常值 1.5f) */
    {
        auto m = makeMsg(FP_WRITE_REQ, 5U, 4U, 0U, kNode, 2U);
        m.payload.write_req.index     = 0x2001U;
        m.payload.write_req.data_type = FP_VALUE_F32;
        m.payload.write_req.data_len  = 4U;
        ByteOrder_WriteLE32(m.payload.write_req.value, 0x3FC00000U); /* 1.5f */
        const auto rx = verifyRoundTrip(m, kNode);
        EXPECT_EQ(ByteOrder_ReadLE32(rx.payload.write_req.value), 0x3FC00000U);
    }
    /* 18. FP_OBJECT_RESP */
    {
        auto m = makeMsg(FP_OBJECT_RESP, 4U, 4U, kNode, 0U, 3U, FP_FLAG_RESPONSE_FINAL);
        m.payload.object_resp.index     = 0x2010U;
        m.payload.object_resp.result    = FP_RESULT_OK;
        m.payload.object_resp.data_type = FP_VALUE_U32;
        m.payload.object_resp.data_len  = 4U;
        ByteOrder_WriteLE32(m.payload.object_resp.value, 42U);
        const auto rx = verifyRoundTrip(m, FP_NODE_HOST);
        EXPECT_EQ(ByteOrder_ReadLE32(rx.payload.object_resp.value), 42U);
    }
    /* 19. FP_EXEC_REQ */
    {
        auto m = makeMsg(FP_EXEC_REQ, 5U, 4U, 0U, kNode, 4U);
        m.payload.exec_req = {0x5000U, 1U, 99U};
        const auto rx = verifyRoundTrip(m, kNode);
        EXPECT_EQ(rx.payload.exec_req.argument, 99U);
    }
    /* 20. FP_EXEC_RESULT */
    {
        auto m = makeMsg(FP_EXEC_RESULT, 4U, 4U, kNode, 0U, 5U, FP_FLAG_RESPONSE_FINAL);
        m.payload.exec_result = {0x5000U, 1U, FP_RESULT_OK, 7U, 0U, 1000U};
        const auto rx = verifyRoundTrip(m, FP_NODE_HOST);
        EXPECT_EQ(rx.payload.exec_result.progress_permille, 1000U);
    }
}

TEST(FingerProtocolTest, EnvelopeAndPayloadValidationGates)
{
    fp_frame_t frame{};

    /* 1. 非急停报文禁止广播 */
    auto sp = makeMsg(FP_SETPOINT, 2U, 1U, 0U, FP_BROADCAST, 1U);
    sp.payload.setpoint = {0U, FP_MODE_POSITION, 100U, 0, 0, 0, 100U, 100U};
    EXPECT_EQ(fp_encode(&sp, &frame), FP_ADDRESS);

    /* 2. 速度模式超过速度限幅必须拒收 */
    sp.id.destination                   = 2U;
    sp.payload.setpoint.mode            = FP_MODE_VELOCITY;
    sp.payload.setpoint.validity_ms     = 10U;
    sp.payload.setpoint.velocity_urad_s = -501;
    sp.payload.setpoint.velocity_limit_urad_s = 500U;
    EXPECT_EQ(fp_encode(&sp, &frame), FP_PAYLOAD);

    /* 3. 对象字典拒绝 IEEE-754 float32 NaN / Inf */
    auto wr = makeMsg(FP_WRITE_REQ, 5U, 4U, 0U, 2U, 2U);
    wr.payload.write_req.index     = 0x2001U;
    wr.payload.write_req.data_type = FP_VALUE_F32;
    wr.payload.write_req.data_len  = 4U;
    ByteOrder_WriteLE32(wr.payload.write_req.value, 0x7FC00000U); /* NaN */
    EXPECT_EQ(fp_encode(&wr, &frame), FP_PAYLOAD);

    /* 4. 解码失败不得修改输出 *message */
    auto hb = makeMsg(FP_HEARTBEAT, 3U, 2U, 2U, 0U, 1U);
    hb.payload.heartbeat = {FP_STATE_STANDBY, 0U, 100U, 1U, 0U};
    ASSERT_EQ(fp_encode(&hb, &frame), FP_OK);
    frame.data[0] = 99U; /* 破坏主版本号 */

    fp_message_t sentinel{};
    sentinel.sequence = 0xBEEFU;
    fp_rx_info_t info{};
    EXPECT_EQ(fp_decode(&frame, FP_NODE_HOST, &sentinel, &info), FP_VERSION);
    EXPECT_EQ(sentinel.sequence, 0xBEEFU);
    EXPECT_EQ(info.status, FP_VERSION);
}
