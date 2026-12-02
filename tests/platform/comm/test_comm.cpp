/*!
    \file       test_comm.cpp
    \brief      GoogleTest 单元测试：plat::comm (CommHub / CanFdTransport / SessionLease)
*/
#include <gtest/gtest.h>

#include "fake_can_hw.hpp"
#include "plat/comm/can_fd_transport.hpp"
#include "plat/comm/comm_hub.hpp"
#include "plat/comm/session_lease.hpp"
#include "plat/comm/telemetry_schedulers.hpp"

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

TEST(TelemetrySchedulersTest, PhasedGridUniformAndMultiRateStagger)
{
    plat::comm::PhasedGrid<4U> grid{};
    grid.reset();

    uint8_t  ch  = 0xFFU;
    uint16_t seq = 0xFFFFU;

    /* 100 Hz (10000 us) 分 4 通道均分错相：0 / 2500 / 5000 / 7500 us */
    ASSERT_TRUE(grid.nextUniform(1U, 1U, 1000U, 0U, 100U, 4U, ch, seq));
    EXPECT_EQ(ch, 0U);
    EXPECT_EQ(seq, 0U);
    EXPECT_FALSE(grid.nextUniform(1U, 1U, 3499U, 0U, 100U, 4U, ch, seq));

    ASSERT_TRUE(grid.nextUniform(1U, 1U, 3500U, 0U, 100U, 4U, ch, seq));
    EXPECT_EQ(ch, 1U);
    EXPECT_EQ(seq, 0U);

    ASSERT_TRUE(grid.nextUniform(1U, 1U, 6000U, 0U, 100U, 4U, ch, seq));
    EXPECT_EQ(ch, 2U);
    EXPECT_EQ(seq, 0U);

    ASSERT_TRUE(grid.nextUniform(1U, 1U, 8500U, 0U, 100U, 4U, ch, seq));
    EXPECT_EQ(ch, 3U);
    EXPECT_EQ(seq, 0U);

    ASSERT_TRUE(grid.nextUniform(1U, 1U, 11000U, 0U, 100U, 4U, ch, seq));
    EXPECT_EQ(ch, 0U);
    EXPECT_EQ(seq, 1U);

    /* 同 session 改代次保留序号但重排相位 (phase_us=500 -> 20500 才到点)；换 session 清零序号 */
    EXPECT_FALSE(grid.nextUniform(1U, 2U, 20000U, 500U, 100U, 4U, ch, seq));
    ASSERT_TRUE(grid.nextUniform(1U, 2U, 20500U, 500U, 100U, 4U, ch, seq));
    EXPECT_EQ(ch, 0U);
    EXPECT_EQ(seq, 2U);
    ASSERT_TRUE(grid.nextUniform(2U, 3U, 30000U, 0U, 100U, 4U, ch, seq));
    EXPECT_EQ(ch, 0U);
    EXPECT_EQ(seq, 0U);

    /* 多速率共相位轮询 */
    plat::comm::PhasedGrid<2U> mr{};
    const uint16_t             rates[2] = {50U, 100U};
    ASSERT_TRUE(mr.nextMultiRate(1U, 1U, 0U, 0U, rates, 2U, ch, seq));
    EXPECT_EQ(ch, 0U);
    ASSERT_TRUE(mr.nextMultiRate(1U, 1U, 0U, 0U, rates, 2U, ch, seq));
    EXPECT_EQ(ch, 1U);
    ASSERT_TRUE(mr.nextMultiRate(1U, 1U, 10000U, 0U, rates, 2U, ch, seq));
    EXPECT_EQ(ch, 1U);
    EXPECT_EQ(seq, 1U);
    EXPECT_FALSE(mr.nextMultiRate(1U, 1U, 19999U, 0U, rates, 2U, ch, seq));
    ASSERT_TRUE(mr.nextMultiRate(1U, 1U, 20000U, 0U, rates, 2U, ch, seq));
    EXPECT_EQ(ch, 0U);
    EXPECT_EQ(seq, 1U);
}

TEST(TelemetrySchedulersTest, FaultEdgeAndHeartbeatScheduling)
{
    plat::comm::FaultEdgeTracker edge{};
    edge.reset();

    uint16_t seq = 0xFFFFU;
    /* 正常状态无故障变化不触发 */
    EXPECT_FALSE(edge.shouldEmit(10U, 0U, 1U, false, seq));

    /* 新故障边沿触发，未 commit 不推进状态，commit 后限频冷却 50ms */
    ASSERT_TRUE(edge.shouldEmit(10U, 0x04U, 5U, true, seq));
    EXPECT_EQ(seq, 0U);
    edge.commit(10U, 50U, 0x04U, 5U);

    EXPECT_FALSE(edge.shouldEmit(20U, 0x04U, 5U, true, seq)); /* 相同状态不重复触发 */
    EXPECT_FALSE(edge.shouldEmit(40U, 0x08U, 5U, true, seq)); /* 冷却期内被限频 */

    ASSERT_TRUE(edge.shouldEmit(60U, 0x08U, 5U, true, seq));
    EXPECT_EQ(seq, 1U);
    edge.commit(60U, 50U, 0x08U, 5U);

    /* 恢复到无故障且非停机/故障态时静默同步基线不发事件 */
    EXPECT_FALSE(edge.shouldEmit(120U, 0U, 1U, false, seq));
    /* 再次故障时立刻触发且序号继续递增 */
    ASSERT_TRUE(edge.shouldEmit(120U, 0x01U, 5U, true, seq));
    EXPECT_EQ(seq, 2U);

    plat::comm::HeartbeatScheduler hb{};
    hb.reset();
    ASSERT_TRUE(hb.isDue(0U, seq));
    EXPECT_EQ(seq, 0U);
    hb.commit(0U, 200U);

    EXPECT_FALSE(hb.isDue(199U, seq));
    ASSERT_TRUE(hb.isDue(200U, seq));
    EXPECT_EQ(seq, 1U);
    hb.commit(200U, 200U);
    EXPECT_FALSE(hb.isDue(399U, seq));
    ASSERT_TRUE(hb.isDue(400U, seq));
    EXPECT_EQ(seq, 2U);
}
