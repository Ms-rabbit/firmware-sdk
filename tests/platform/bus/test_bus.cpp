/*!
    \file       test_bus.cpp
    \brief      GoogleTest 单元测试：plat::bus (纯 C11 CanBus & UartBus)
*/
#include <gtest/gtest.h>

#include "fake_can_hw.hpp"
#include "fake_uart_hw.hpp"
#include "plat/bus/can_bus.h"
#include "plat/bus/uart_bus.h"

#include <cstring>
#include <vector>

/* =========================================================================
 * 1. CanBus (纯 C11) 测试
 * ========================================================================= */
TEST(CanBusTest, InitFilterTxTimeoutHardClearAndBusOffRecovery)
{
    test::FakeCanHw hw{};
    CanBus_t        bus{};
    CanBus_Config_t cfg{&test::FakeCanHw::kOps, &hw};

    /* 时钟为 0 拒绝初始化 */
    hw.clock_hz = 0U;
    EXPECT_FALSE(CanBus_Init(&bus, &cfg));

    hw.clock_hz = 80000000U;
    ASSERT_TRUE(CanBus_Init(&bus, &cfg));
    EXPECT_EQ(hw.arm_rx_calls, 1U);

    /* 远程帧丢弃并统计，数据帧正常弹出且记录 overrun */
    CanBusFrame_t f_remote{};
    f_remote.id = 0x10U;
    hw.injectRx(f_remote, false, true);

    CanBusFrame_t f_data{};
    f_data.id  = 0x12345U;
    f_data.len = 8U;
    f_data.dlc = 8U;
    f_data.ext = 1U;
    hw.injectRx(f_data, true, false);

    CanBusFrame_t  rx{};
    CanBus_Stats_t st{};
    EXPECT_FALSE(CanBus_PollRx(&bus, &rx));
    CanBus_GetStats(&bus, &st);
    EXPECT_EQ(st.rx_remote_count, 1U);

    ASSERT_TRUE(CanBus_PollRx(&bus, &rx));
    EXPECT_EQ(rx.id, 0x12345U);
    CanBus_GetStats(&bus, &st);
    EXPECT_EQ(st.rx_overrun_count, 1U);

    /* 正常发送与 ACK 完成 */
    ASSERT_TRUE(CanBus_SubmitTx(&bus, &f_data, 10U, 20U));
    EXPECT_TRUE(CanBus_IsTxBusy(&bus));
    EXPECT_FALSE(CanBus_SubmitTx(&bus, &f_data, 11U, 20U));
    hw.finishTxAck();
    EXPECT_EQ(CanBus_Step(&bus, 12U).tx, CAN_BUS_TX_EVENT_SENT);
    EXPECT_FALSE(CanBus_IsTxBusy(&bus));
    CanBus_GetStats(&bus, &st);
    EXPECT_EQ(st.tx_complete_count, 1U);

    /* 两阶段超时防死锁 + 32 位时间戳回绕安全 */
    hw.suppress_abort_complete = true;
    const uint32_t t0          = 0xFFFFFFF0U;
    ASSERT_TRUE(CanBus_SubmitTx(&bus, &f_data, t0, 20U));
    EXPECT_EQ(CanBus_Step(&bus, t0 + 19U).tx, CAN_BUS_TX_EVENT_NONE);
    EXPECT_EQ(CanBus_Step(&bus, t0 + 20U).tx, CAN_BUS_TX_EVENT_NONE); /* 软 Abort (跨回绕点) */
    EXPECT_EQ(hw.abort_tx_calls, 1U);
    CanBus_GetStats(&bus, &st);
    EXPECT_EQ(st.tx_timeout_count, 1U);
    EXPECT_EQ(CanBus_Step(&bus, t0 + 119U).tx, CAN_BUS_TX_EVENT_NONE);
    EXPECT_EQ(CanBus_Step(&bus, t0 + 120U).tx, CAN_BUS_TX_EVENT_FAILED); /* 20 + 100ms 宽限期满硬清 */
    EXPECT_FALSE(CanBus_IsTxBusy(&bus));
    hw.suppress_abort_complete = false;

    /* Bus-Off 边沿进入中止在途帧 + 恢复时重挂接收邮箱 */
    ASSERT_TRUE(CanBus_SubmitTx(&bus, &f_data, 300U, 50U));
    hw.bus_off       = true;
    const auto e_off = CanBus_Step(&bus, 305U);
    EXPECT_EQ(e_off.bus, CAN_BUS_EDGE_ENTERED_BUS_OFF);
    EXPECT_EQ(e_off.tx, CAN_BUS_TX_EVENT_FAILED);
    EXPECT_FALSE(CanBus_IsTxBusy(&bus));

    hw.bus_off                = false;
    const uint32_t arm_before = hw.arm_rx_calls;
    EXPECT_EQ(CanBus_Step(&bus, 310U).bus, CAN_BUS_EDGE_RECOVERED);
    EXPECT_GT(hw.arm_rx_calls, arm_before);
}

/* =========================================================================
 * 2. UartBus (零 OS 依赖纯 C11) 测试
 * ========================================================================= */
TEST(UartBusTest, TxStateMachineChainedCallbackAndWireShifting)
{
    test::FakeUartHw hw{};
    UartBus_t        bus{};
    UartBus_Config_t cfg{&test::FakeUartHw::kOps, &hw, 500000U, true};

    ASSERT_EQ(UartBus_Init(&bus, &cfg), UART_BUS_OK);
    EXPECT_TRUE(UartBus_IsInitialized(&bus));
    EXPECT_FALSE(UartBus_IsReady(&bus));
    ASSERT_EQ(UartBus_Start(&bus), UART_BUS_OK);
    EXPECT_TRUE(UartBus_IsReady(&bus));

    uint32_t tx_cb_hits = 0U;
    UartBus_RegisterTxCallback(
        &bus,
        [](void* ctx) { (*static_cast<uint32_t*>(ctx))++; },
        &tx_cb_hits);

    const uint8_t frame[5] = {0x01U, 0x02U, 0x03U, 0x04U, 0x05U};
    hw.wire_tx_complete    = false;

    ASSERT_EQ(UartBus_TransmitAsync(&bus, frame, sizeof(frame)), UART_BUS_OK);
    EXPECT_EQ(UartBus_GetTxState(&bus), UART_BUS_TX_STATE_DMA_BUSY);

    /* DMA 繁忙期间拒绝覆盖并累计 tx_busy_rejected */
    EXPECT_EQ(UartBus_TransmitAsync(&bus, frame, sizeof(frame)), UART_BUS_ERR_BUSY);
    UartBus_Stats_t st{};
    UartBus_GetStats(&bus, &st);
    EXPECT_EQ(st.tx_busy_rejected, 1U);

    /* DMA 完成但引脚仍在移位 -> WIRE_SHIFTING，同时触发链式回调 */
    UartBus_OnTxComplete_ISR(&bus);
    EXPECT_EQ(tx_cb_hits, 1U);
    EXPECT_EQ(UartBus_GetTxState(&bus), UART_BUS_TX_STATE_WIRE_SHIFTING);
    EXPECT_FALSE(UartBus_IsTxIdle(&bus));

    /* 物理引脚移位完毕 -> IDLE */
    hw.wire_tx_complete = true;
    EXPECT_TRUE(UartBus_IsTxIdle(&bus));
    EXPECT_EQ(UartBus_GetTxState(&bus), UART_BUS_TX_STATE_IDLE);
}

TEST(UartBusTest, RxDmaWraparoundOverflowAndFlush)
{
    test::FakeUartHw hw{};
    UartBus_t        bus{};
    UartBus_Config_t cfg{&test::FakeUartHw::kOps, &hw, 500000U, true};
    ASSERT_EQ(UartBus_Init(&bus, &cfg), UART_BUS_OK);
    ASSERT_EQ(UartBus_Start(&bus), UART_BUS_OK);

    size_t notify_total = 0U;
    UartBus_RegisterRxNotifyCallback(
        &bus,
        [](void* ctx, size_t n) { (*static_cast<size_t*>(ctx)) += n; },
        &notify_total);

    /* 1. 制造 DMA 缓冲区跨 256 字节边界回绕接收 (先喂 240B 并读走，再喂 32B 跨尾回绕) */
    std::vector<uint8_t> chunk1(240U, 0xAAU);
    hw.injectDmaRx(chunk1.data(), static_cast<uint16_t>(chunk1.size()));
    UartBus_OnRxIdle_ISR(&bus, 100U);
    EXPECT_EQ(UartBus_GetRxState(&bus), UART_BUS_RX_STATE_HAVE_DATA);

    uint8_t  out[256]{};
    uint32_t ts = 0U;
    EXPECT_EQ(UartBus_ReadStreamTimed(&bus, out, &ts, sizeof(out)), 240U);
    EXPECT_EQ(ts, 100U);
    EXPECT_EQ(UartBus_GetRxState(&bus), UART_BUS_RX_STATE_EMPTY);

    uint8_t chunk2[32]{};
    for (uint8_t i = 0U; i < 32U; ++i)
    {
        chunk2[i] = static_cast<uint8_t>(i + 1U);
    }
    hw.injectDmaRx(chunk2, 32U);
    UartBus_OnRxIdle_ISR(&bus, 250U);
    EXPECT_EQ(UartBus_ReadStreamTimed(&bus, out, &ts, sizeof(out)), 32U);
    EXPECT_EQ(ts, 250U);
    EXPECT_EQ(std::memcmp(out, chunk2, 32U), 0);
    EXPECT_EQ(notify_total, 272U);

    /* 2. 填满接收流触发溢出统计与 FULL 状态，再 FlushRx 清空 */
    std::vector<uint8_t> burst(200U, 0x55U);
    hw.injectDmaRx(burst.data(), 200U);
    UartBus_OnRxIdle_ISR(&bus, 300U);
    hw.injectDmaRx(burst.data(), 100U); /* 200 + 100 > 256 -> 应丢弃 44B */
    UartBus_OnRxIdle_ISR(&bus, 301U);

    EXPECT_EQ(UartBus_GetRxState(&bus), UART_BUS_RX_STATE_FULL);
    UartBus_Stats_t st{};
    UartBus_GetStats(&bus, &st);
    EXPECT_EQ(st.rx_overflow_dropped, 44U);

    UartBus_FlushRx(&bus);
    EXPECT_EQ(UartBus_GetRxState(&bus), UART_BUS_RX_STATE_EMPTY);
}
