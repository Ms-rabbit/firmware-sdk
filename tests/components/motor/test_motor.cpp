/*!
    \file       test_motor.cpp
    \brief      GoogleTest 单元测试：sdk::motor (通用 TxScheduler / gaia_protocol / GaiaMotorDriver 端到端闭环)
*/
#include <gtest/gtest.h>

#include "fake_uart_hw.hpp"
#include "plat/base/byte_order.h"
#include "sdk/motor/gaia_motor_driver.hpp"
#include "sdk/motor/tx_scheduler.hpp"

#include <array>
#include <cstring>

namespace {

std::array<uint8_t, 20U> buildGaiaRxFrame(uint8_t index, const uint8_t payload[8])
{
    std::array<uint8_t, 20U> f{};
    f[0] = sdk::motor::detail::gaia_protocol::kHeader0;
    f[1] = sdk::motor::detail::gaia_protocol::kHeader1;
    f[2] = 0U;
    f[3] = 20U;
    f[4] = 0U;
    f[5] = 0U;
    f[6] = index;
    f[7] = 0U;
    std::memcpy(f.data() + 8U, payload, 8U);
    const uint16_t crc = sdk::motor::detail::gaia_protocol::calculateCrc(f.data() + 4U, 12U);
    ByteOrder_WriteLE16(f.data() + 16U, crc);
    f[18] = 0U;
    f[19] = 0U;
    return f;
}

void feedRxFrame(test::FakeUartHw& hw, UartBus_t& bus, uint8_t index, const uint8_t payload[8], uint32_t now_ms)
{
    const auto f = buildGaiaRxFrame(index, payload);
    hw.injectDmaRx(f.data(), static_cast<uint16_t>(f.size()));
    UartBus_OnRxIdle_ISR(&bus, now_ms);
}

struct GapTimerFake {
    uint32_t start_calls{0U};
    bool     armed{false};

    static void start(void* ctx)
    {
        auto* self = static_cast<GapTimerFake*>(ctx);
        self->start_calls++;
        self->armed = true;
    }
};

} // namespace

TEST(GaiaProtocolTest, PackUnpackCrcAndRejectMalformed)
{
    namespace gp = sdk::motor::detail::gaia_protocol;
    uint8_t frame[20]{};

    ASSERT_EQ(gp::packPositionFrame(1U, 90.0f, frame), 20U);
    EXPECT_EQ(frame[0], 0x55U);
    EXPECT_EQ(frame[1], 0xAAU);
    EXPECT_EQ(frame[4], 1U);
    EXPECT_EQ(frame[14], gp::kCmdSetRef);
    EXPECT_EQ(ByteOrder_ReadLE16S(frame + 8U), 90 * 128);

    /* 非法零量化微小非零速度与非法 dev_id 均被拒绝 */
    EXPECT_EQ(gp::packVelocityFrame(1U, 0.0001f, frame), 0U);
    EXPECT_EQ(gp::packStopFrame(0U, frame), 0U);

    uint8_t payload[8] = {7U, 0U, 103U, 80U, 0x00U, 0x2DU, 0x00U, 0x0CU}; /* Info1: fsm=7 */
    auto    rx         = buildGaiaRxFrame(1U, payload);

    gp::ParseOutput out{};
    EXPECT_EQ(gp::unpackFeedback(rx.data(), 10U, out), gp::ParseResult::NeedMoreData);
    EXPECT_EQ(gp::unpackFeedback(rx.data(), rx.size(), out), gp::ParseResult::FrameOk);
    EXPECT_EQ(out.index, 1U);
    EXPECT_EQ(out.payload[0], 7U);

    rx[10] ^= 0xFFU;
    EXPECT_EQ(gp::unpackFeedback(rx.data(), rx.size(), out), gp::ParseResult::CrcError);
}

TEST(TxSchedulerTest, GenericFrameSizePriorityAntiStarvationAndWraparound)
{
    /* 验证与 Gaia 帧长/0xA0 彻底解耦：使用任意 12 字节帧长与深度 4 */
    sdk::motor::TxScheduler<12U, 4U> sched{};
    uint8_t                          normal_f[12]{0x11U};
    uint8_t                          target_f[12]{0x22U};
    uint8_t                          stop_f[12]{0x33U};
    uint8_t                          out[12]{};

    /* 1. 32 位时间戳跨回绕点 deadline 判定验证 */
    const uint32_t t_near_wrap = 0xFFFFFFFEU;
    const uint32_t deadline    = t_near_wrap + 5U; /* 回绕到 3U */
    ASSERT_EQ(sched.pushTarget(target_f, 1U, deadline, t_near_wrap), sdk::motor::SendResult::Queued);
    ASSERT_EQ(sched.pushNormal(normal_f, false), sdk::motor::SendResult::Queued);

    EXPECT_EQ(sched.popNext(static_cast<uint32_t>(deadline - 1U), out), sdk::motor::TxPopResult::TargetFrame);
    EXPECT_EQ(out[0], 0x22U);
    EXPECT_EQ(sched.popNext(static_cast<uint32_t>(deadline - 1U), out), sdk::motor::TxPopResult::NormalFrame);
    EXPECT_EQ(out[0], 0x11U);

    EXPECT_EQ(sched.pushTarget(target_f, 2U, deadline, static_cast<uint32_t>(deadline + 1U)),
              sdk::motor::SendResult::Expired);

    /* 2. 10:1 防饿死让渡机制 */
    sched.reset();
    ASSERT_EQ(sched.pushNormal(normal_f, false), sdk::motor::SendResult::Queued);
    for (uint32_t i = 1U; i <= 10U; ++i)
    {
        ASSERT_EQ(sched.pushTarget(target_f, i, 1000U, 100U), sdk::motor::SendResult::Queued);
        EXPECT_EQ(sched.popNext(100U, out), sdk::motor::TxPopResult::TargetFrame);
    }
    ASSERT_EQ(sched.pushTarget(target_f, 11U, 1000U, 100U), sdk::motor::SendResult::Queued);
    EXPECT_EQ(sched.popNext(100U, out), sdk::motor::TxPopResult::NormalFrame);

    /* 3. Stop 抢发阻断普通控制帧，但 allow_when_stopped=true 的配置/回滚帧仍放行 */
    ASSERT_EQ(sched.pushStop(stop_f), sdk::motor::SendResult::Queued);
    EXPECT_EQ(sched.pushTarget(target_f, 12U, 1000U, 100U), sdk::motor::SendResult::Blocked);
    EXPECT_EQ(sched.pushNormal(normal_f, false), sdk::motor::SendResult::Blocked);
    EXPECT_EQ(sched.pushNormal(normal_f, true), sdk::motor::SendResult::Queued);
    EXPECT_EQ(sched.popNext(100U, out), sdk::motor::TxPopResult::StopFrame);
    EXPECT_EQ(sched.popNext(100U, out), sdk::motor::TxPopResult::NormalFrame);
}

TEST(GaiaMotorDriverTest, EndToEndOptionalLimitsDirectEnableAndRollback)
{
    test::FakeUartHw       uart_hw{};
    UartBus_t              uart_bus{};
    const UartBus_Config_t uart_cfg{&test::FakeUartHw::kOps, &uart_hw, 500000U, true};
    ASSERT_EQ(UartBus_Init(&uart_bus, &uart_cfg), UART_BUS_OK);
    ASSERT_EQ(UartBus_Start(&uart_bus), UART_BUS_OK);

    GapTimerFake                gap_timer{};
    sdk::motor::GaiaMotorDriver drv{uart_bus, &GapTimerFake::start, &gap_timer, 1U};
    ASSERT_EQ(drv.init(), sdk::motor::InitResult::Success);
    drv.setWatchdogMs(100U);

    uint16_t sim_max_cur   = 3000U;
    uint16_t sim_spd_limit = 500U;
    uint8_t  sim_mode      = 0U;
    uint8_t  sim_fsm       = 0U;
    uint32_t now_ms        = 10U;

    auto pumpMotor = [&]() {
        for (int guard = 0; guard < 8; ++guard)
        {
            const uint32_t tx_before = uart_hw.tx_start_calls;
            drv.poll(now_ms);
            if ((uart_hw.tx_start_calls == tx_before) && !gap_timer.armed && UartBus_IsTxIdle(&uart_bus))
            {
                break;
            }
            if (!UartBus_IsTxIdle(&uart_bus))
            {
                const auto tx = uart_hw.last_tx_bytes;
                UartBus_OnTxComplete_ISR(&uart_bus);
                if (gap_timer.armed)
                {
                    gap_timer.armed = false;
                    drv.handleDelayTimerElapsed();
                }
                if (tx.size() == 20U)
                {
                    if (tx[4] == 0xA0U)
                    {
                        const uint8_t  reg = tx[9];
                        const uint16_t val = ByteOrder_ReadLE16(tx.data() + 12U);
                        if (reg == sdk::motor::gaia_reg::kInfo4)
                        {
                            uint8_t p[8] = {1U, 1U, 1U, 0U, 0U, 0U, 0U, 0U};
                            ByteOrder_WriteLE16(p + 4U, sim_max_cur);
                            ByteOrder_WriteLE16(p + 6U, 500U);
                            feedRxFrame(uart_hw, uart_bus, sdk::motor::gaia_reg::kInfo4, p, now_ms + 1U);
                        }
                        else if (reg == sdk::motor::gaia_reg::kInfo6)
                        {
                            uint8_t p[8] = {0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};
                            ByteOrder_WriteLE16(p + 6U, sim_spd_limit);
                            feedRxFrame(uart_hw, uart_bus, sdk::motor::gaia_reg::kInfo6, p, now_ms + 1U);
                        }
                        else if (reg == sdk::motor::gaia_reg::kMode)     { sim_mode = static_cast<uint8_t>(val); }
                        else if (reg == sdk::motor::gaia_reg::kMaxCur)   { sim_max_cur = val; }
                        else if (reg == sdk::motor::gaia_reg::kSpdLimit) { sim_spd_limit = val; }
                    }
                    else if (tx[4] == 1U)
                    {
                        if (tx[14] == sdk::motor::detail::gaia_protocol::kCmdEnable)  { sim_fsm = 7U; }
                        if (tx[14] == sdk::motor::detail::gaia_protocol::kCmdDisable) { sim_fsm = 0U; }
                    }
                }
            }
            now_ms += 2U;
            uint8_t info1[8] = {sim_fsm, 0U, 103U, 75U, 0x00U, 0x05U, 0x00U, 0x0CU};
            feedRxFrame(uart_hw, uart_bus, 1U, info1, now_ms);
        }
    };

    /* 1. 零限幅策略（默认 Position，current_limit_q15=0, speed_limit_q15=0）：不改寄存器直接使能与失能 */
    ASSERT_EQ(drv.enable(), sdk::motor::SendResult::Queued);
    for (int i = 0; i < 15 && drv.controlState() != sdk::motor::ControlState::Enabled; ++i)
    {
        pumpMotor();
    }
    ASSERT_EQ(drv.controlState(), sdk::motor::ControlState::Enabled);
    EXPECT_EQ(sim_mode, sdk::motor::detail::gaia_protocol::kModePosition);
    EXPECT_EQ(sim_max_cur, 3000U);
    EXPECT_EQ(sim_spd_limit, 500U);

    ASSERT_EQ(drv.disable(), sdk::motor::SendResult::Queued);
    for (int i = 0; i < 10 && drv.controlState() != sdk::motor::ControlState::Standby; ++i)
    {
        pumpMotor();
    }
    ASSERT_EQ(drv.controlState(), sdk::motor::ControlState::Standby);

    /* 2. 启用可选安全限幅（Current 模式 + 临时限流 1000 + 限速 50）：验证改写、提交与失能自动回滚 */
    sdk::motor::GaiaEnableConfig safe_cfg{};
    safe_cfg.mode              = sdk::motor::ControlMode::Current;
    safe_cfg.current_limit_q15 = 1000U;
    safe_cfg.speed_limit_q15   = 50U;
    drv.setEnableConfig(safe_cfg);

    ASSERT_EQ(drv.enable(), sdk::motor::SendResult::Queued);
    for (int i = 0; i < 20 && drv.controlState() != sdk::motor::ControlState::Enabled; ++i)
    {
        pumpMotor();
    }
    ASSERT_EQ(drv.controlState(), sdk::motor::ControlState::Enabled);
    EXPECT_EQ(sim_mode, sdk::motor::detail::gaia_protocol::kModeCurrent);
    EXPECT_EQ(sim_max_cur, 1000U);
    EXPECT_EQ(sim_spd_limit, 50U);

    sdk::motor::Command cur_cmd{};
    cur_cmd.mode        = sdk::motor::ControlMode::Current;
    cur_cmd.current_ma  = 500;
    cur_cmd.deadline_ms = now_ms + 20U;
    EXPECT_EQ(drv.submit(cur_cmd), sdk::motor::SendResult::Queued);

    ASSERT_EQ(drv.disable(), sdk::motor::SendResult::Queued);
    for (int i = 0; i < 20 && drv.controlState() != sdk::motor::ControlState::Standby; ++i)
    {
        pumpMotor();
    }
    ASSERT_EQ(drv.controlState(), sdk::motor::ControlState::Standby);
    EXPECT_EQ(sim_max_cur, 3000U);
    EXPECT_EQ(sim_spd_limit, 500U);

    /* 3. 遥测看门狗超时判离线 */
    drv.poll(now_ms + 150U);
    EXPECT_FALSE(drv.isOnline());
}

TEST(GaiaMotorDriverTest, BootStopGuardAndConfigurablePositionSpeed)
{
    test::FakeUartHw       uart_hw{};
    UartBus_t              uart_bus{};
    const UartBus_Config_t uart_cfg{&test::FakeUartHw::kOps, &uart_hw, 500000U, true};
    ASSERT_EQ(UartBus_Init(&uart_bus, &uart_cfg), UART_BUS_OK);
    ASSERT_EQ(UartBus_Start(&uart_bus), UART_BUS_OK);

    GapTimerFake                gap_timer{};
    sdk::motor::GaiaMotorDriver drv{uart_bus, &GapTimerFake::start, &gap_timer, 1U};
    ASSERT_EQ(drv.init(), sdk::motor::InitResult::Success);
    drv.setWatchdogMs(500U);
    drv.setPositionSpeedRpm(1500.0f);
    EXPECT_FLOAT_EQ(drv.positionSpeedRpm(), 1500.0f);

    /* 1. 上电防残留 STOP 守卫：裸板无反馈时保持 Standby 而不报障，同时拒绝 Enable */
    drv.poll(10U);
    drv.requestBootStop();
    EXPECT_TRUE(drv.isBootStopPending());
    EXPECT_FALSE(drv.isDisabledConfirmed());
    EXPECT_EQ(drv.enable(), sdk::motor::SendResult::Blocked);

    /* 模拟无电机 100ms 轮询：绝不触发 Fault */
    for (uint32_t t = 12U; t <= 100U; t += 10U)
    {
        drv.poll(t);
        if (!UartBus_IsTxIdle(&uart_bus))
        {
            UartBus_OnTxComplete_ISR(&uart_bus);
            if (gap_timer.armed)
            {
                gap_timer.armed = false;
                drv.handleDelayTimerElapsed();
            }
        }
        EXPECT_EQ(drv.controlState(), sdk::motor::ControlState::Standby);
    }
    EXPECT_TRUE(drv.isBootStopPending());

    /* 2. 收到 STOP 发出后的新鲜 Info1 (FSM=0) -> 解除 boot_stop_pending 且 disabled_confirmed=true */
    uint8_t idle_info1[8] = {0U, 0U, 103U, 75U, 0x00U, 0x00U, 0x00U, 0x0CU};
    feedRxFrame(uart_hw, uart_bus, 1U, idle_info1, 105U);
    drv.poll(106U);
    EXPECT_FALSE(drv.isBootStopPending());
    EXPECT_TRUE(drv.isDisabledConfirmed());
    EXPECT_EQ(drv.controlState(), sdk::motor::ControlState::Standby);

    /* 3. 可配位置模式参考转速正确编码到位置帧字节 [10..11] */
    uint8_t frame[20]{};
    sdk::motor::Command pos_cmd{};
    pos_cmd.mode          = sdk::motor::ControlMode::Position;
    pos_cmd.position_urad = 0;
    ASSERT_EQ(sdk::motor::detail::gaia_protocol::packCommandFrame(1U, pos_cmd, frame, 1500.0f), 20U);
    EXPECT_EQ(ByteOrder_ReadLE16S(frame + 10U), sdk::motor::detail::gaia_protocol::rpmToQ15(1500.0f));
}
