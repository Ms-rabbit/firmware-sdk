/*!
    \file       test_comm.cpp
    \brief      GoogleTest 单元测试：plat::comm (CommHub / CanFdTransport / SessionLease)
*/
#include <gtest/gtest.h>

#include "fake_can_hw.hpp"
#include "plat/comm/can_fd_transport.hpp"
#include "plat/comm/comm_hub.hpp"
#include "plat/comm/session_lease.hpp"

#include <deque>
#include <vector>

namespace {

class DummyRxHandler final : public plat::comm::IRxHandler {
public:
    uint32_t          count{0U};
    plat::comm::Frame last{};

    void onRx(const plat::comm::Frame& frame, uint32_t /*now_ms*/) override
    {
        count++;
        last = frame;
    }
};

class DummyTxChannel final : public plat::comm::ITxChannel {
public:
    uint32_t base_id{0U};
    uint32_t pending{0U};
    uint32_t ack_true{0U};
    uint32_t ack_false{0U};

    explicit DummyTxChannel(uint32_t id) : base_id(id) {}

    bool pollTx(uint32_t /*now_ms*/, plat::comm::Frame& out_frame) override
    {
        if (pending == 0U)
        {
            return false;
        }
        pending--;
        out_frame       = plat::comm::Frame{};
        out_frame.id    = base_id;
        out_frame.len   = 8U;
        out_frame.flags = plat::comm::CanFrameFlag::FdExtBrs;
        return true;
    }

    void onTxDone(bool sent) override
    {
        if (sent) { ack_true++; }
        else      { ack_false++; }
    }
};

class MemoryTransport final : public plat::comm::ITransport {
public:
    uint8_t                        free_slots{3U};
    std::deque<plat::comm::Frame>  rx_in{};
    std::vector<plat::comm::Frame> tx_out{};

    bool popRx(plat::comm::Frame& out_frame) override
    {
        if (rx_in.empty()) { return false; }
        out_frame = rx_in.front();
        rx_in.pop_front();
        return true;
    }

    uint8_t txFreeSlots() const override { return free_slots; }

    bool pushTx(const plat::comm::Frame& frame,
                uint8_t /*policy*/,
                plat::comm::ITxChannel* source,
                uint32_t /*now_ms*/) override
    {
        if (free_slots == 0U) { return false; }
        free_slots--;
        tx_out.push_back(frame);
        if (source != nullptr) { source->onTxDone(true); }
        return true;
    }
};

} // namespace

TEST(CanFdTransportTest, LenToDlcAndDroppableAbortRouting)
{
    EXPECT_EQ(plat::comm::CanFdTransport::lenToDlc(0U), 0U);
    EXPECT_EQ(plat::comm::CanFdTransport::lenToDlc(8U), 8U);
    EXPECT_EQ(plat::comm::CanFdTransport::lenToDlc(12U), 9U);
    EXPECT_EQ(plat::comm::CanFdTransport::lenToDlc(13U), 10U);
    EXPECT_EQ(plat::comm::CanFdTransport::lenToDlc(24U), 12U);
    EXPECT_EQ(plat::comm::CanFdTransport::lenToDlc(64U), 15U);

    constexpr plat::comm::CanTxPolicy kPolicies[2] = {
        {100U, false, plat::comm::CanFrameFlag::FdExtBrs}, /* 0: Reliable */
        { 20U, true,  plat::comm::CanFrameFlag::FdExtBrs}, /* 1: Droppable */
    };

    test::FakeCanHw            hw{};
    plat::comm::CanFdTransport tp{test::FakeCanHw::kOps, &hw, kPolicies, 2U};
    ASSERT_TRUE(tp.init());

    DummyTxChannel    ch_rel{0x100U};
    DummyTxChannel    ch_drop{0x200U};
    plat::comm::Frame f{};
    f.id    = 0x111U;
    f.len   = 16U;
    f.flags = plat::comm::CanFrameFlag::FdExtBrs;

    /* Reliable 帧不受 cancelDroppableTx 影响 */
    ASSERT_TRUE(tp.pushTx(f, 0U, &ch_rel, 10U));
    EXPECT_EQ(tp.txFreeSlots(), 0U);
    tp.cancelDroppableTx();
    EXPECT_EQ(hw.abort_tx_calls, 0U);
    hw.finishTxAck();
    tp.service(11U);
    EXPECT_EQ(ch_rel.ack_true, 1U);
    EXPECT_EQ(tp.txFreeSlots(), 1U);

    /* Droppable 帧被 cancelDroppableTx 中止并回执 onTxDone(false) */
    ASSERT_TRUE(tp.pushTx(f, 1U, &ch_drop, 20U));
    tp.cancelDroppableTx();
    EXPECT_EQ(hw.abort_tx_calls, 1U);
    tp.service(21U);
    EXPECT_EQ(ch_drop.ack_false, 1U);
}

TEST(CommHubTest, ModeGatingWatermarkAndPriorityPreemption)
{
    constexpr uint8_t kModeBasic  = 1U << 0;
    constexpr uint8_t kModeStream = 1U << 1;

    MemoryTransport tp{};
    DummyRxHandler  rx_stream{};
    DummyRxHandler  rx_cmd{};

    const plat::comm::RxRoute routes[] = {
        {0xF00U, 0x100U, kModeStream,              &rx_stream},
        {0xF00U, 0x200U, kModeBasic | kModeStream, &rx_cmd   },
    };

    DummyTxChannel           tx_high{0xA1U};
    DummyTxChannel           tx_low{0xB2U};
    const plat::comm::TxSlot slots[] = {
        {kModeBasic | kModeStream, 0U, 2U, 0U, &tx_high},
        {kModeStream,              1U, 1U, 1U, &tx_low },
    };

    plat::comm::CommHub hub{tp, routes, 2U, slots, 2U};

    hub.setMode(kModeBasic);
    tp.rx_in.push_back(plat::comm::Frame{0x105U, 8U, 0U, {}});
    tp.rx_in.push_back(plat::comm::Frame{0x205U, 8U, 0U, {}});
    hub.stepRx(50U);
    EXPECT_EQ(rx_stream.count, 0U);
    EXPECT_EQ(rx_cmd.count, 1U);

    hub.setMode(kModeStream);
    tp.free_slots   = 3U;
    tx_high.pending = 3U;
    tx_low.pending  = 1U;
    hub.stepTx(60U);
    ASSERT_EQ(tp.tx_out.size(), 2U);
    EXPECT_EQ(tp.tx_out[0].id, 0xA1U);
    EXPECT_EQ(tp.tx_out[1].id, 0xA1U);
    EXPECT_EQ(tx_low.pending, 1U);

    tp.free_slots = 3U;
    hub.stepTx(61U);
    ASSERT_EQ(tp.tx_out.size(), 4U);
    EXPECT_EQ(tp.tx_out[2].id, 0xA1U);
    EXPECT_EQ(tp.tx_out[3].id, 0xB2U);
}

TEST(SessionLeaseTest, BindMaintenanceStreamAndDeactivateLifecycle)
{
    plat::comm::SessionLease lease{};
    lease.reset();

    EXPECT_FALSE(lease.isBound());
    EXPECT_FALSE(lease.canStream());
    EXPECT_FALSE(lease.bind(0U)); /* 0 令牌非法 */

    EXPECT_TRUE(lease.bind(0x1234U));
    EXPECT_TRUE(lease.isBoundTo(0x1234U));
    EXPECT_FALSE(lease.canStream());
    const uint32_t g1 = lease.generation();
    EXPECT_FALSE(lease.bind(0x1234U)); /* 重复绑定未配置同会话不递增代次 */
    EXPECT_EQ(lease.generation(), g1);

    lease.enterMaintenance();
    lease.markConfigured();
    EXPECT_FALSE(lease.canStream());
    EXPECT_FALSE(lease.isActiveFor(0x1234U));

    lease.leaveMaintenance();
    EXPECT_TRUE(lease.canStream());
    EXPECT_TRUE(lease.isActiveFor(0x1234U));
    EXPECT_FALSE(lease.isActiveFor(0x9999U));

    lease.deactivate();
    EXPECT_TRUE(lease.isBoundTo(0x1234U));
    EXPECT_FALSE(lease.canStream());

    lease.close();
    EXPECT_FALSE(lease.isBound());
    EXPECT_EQ(lease.boundId(), 0U);
}
