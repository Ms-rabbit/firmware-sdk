/*!
    \file       test_usb_hid_bus.cpp
    \brief      plat::usb_hid_bus 单元测试（发送、接收队列、回绕、FS/HS 多尺寸共存与 ISR 回调）
*/
#include <gtest/gtest.h>

#include <cstring>

#include "plat/bus/usb_hid_bus.h"

namespace {

constexpr size_t kTestSlots = 9U; /* 可用队列深度 = 8 */

struct FakeUsbHidHw {
    bool tx_ready = true;
    bool tx_ok = true;
    uint32_t tx_count = 0U;
    uint16_t last_tx_len = 0U;
    uint8_t last_tx[512]{};
};

bool fakeSendReport(void *ctx, const uint8_t *report, uint16_t len) {
    auto *hw = static_cast<FakeUsbHidHw *>(ctx);
    if (!hw->tx_ok || (len > sizeof(hw->last_tx))) {
        return false;
    }
    hw->tx_count++;
    hw->last_tx_len = len;
    std::memcpy(hw->last_tx, report, len);
    return true;
}

bool fakeIsTxReady(void *ctx) {
    return static_cast<FakeUsbHidHw *>(ctx)->tx_ready;
}

const UsbHidHwOps_t kFakeUsbOps = {
    fakeSendReport,
    fakeIsTxReady,
};

struct RxCallbackSpy {
    uint32_t count = 0U;
    uint16_t last_len = 0U;
    uint32_t last_ts = 0U;
};

void onRxNotify(void *ctx, const uint8_t *report, uint16_t len, uint32_t ts_ms) {
    (void)report;
    auto *spy = static_cast<RxCallbackSpy *>(ctx);
    spy->count++;
    spy->last_len = len;
    spy->last_ts = ts_ms;
}

TEST(UsbHidBusTest, RejectsInvalidInitAndTransmitsReport) {
    FakeUsbHidHw hw{};
    UsbHidBus_t bus{};
    uint8_t rx_buf[kTestSlots * 64U]{};
    UsbHidBus_SlotMeta_t rx_meta[kTestSlots]{};

    EXPECT_EQ(UsbHidBus_Init(&bus, nullptr), STATUS_ERR_PARAM);

    UsbHidBus_Config_t bad_slots{&kFakeUsbOps, &hw, 64U, rx_buf, rx_meta, 1U};
    EXPECT_EQ(UsbHidBus_Init(&bus, &bad_slots), STATUS_ERR_PARAM);

    UsbHidBus_Config_t cfg{&kFakeUsbOps, &hw, 64U, rx_buf, rx_meta, kTestSlots};
    ASSERT_EQ(UsbHidBus_Init(&bus, &cfg), STATUS_OK);
    EXPECT_TRUE(UsbHidBus_IsInitialized(&bus));
    EXPECT_FALSE(UsbHidBus_IsReady(&bus));

    const uint8_t tx[4] = {0x55U, 0xAAU, 0x10U, 0x20U};
    EXPECT_EQ(UsbHidBus_Transmit(&bus, tx, 4U), STATUS_ERR_PARAM);

    ASSERT_EQ(UsbHidBus_Start(&bus), STATUS_OK);
    EXPECT_TRUE(UsbHidBus_IsReady(&bus));

    EXPECT_EQ(UsbHidBus_Transmit(&bus, tx, 0U), STATUS_ERR_PARAM);
    EXPECT_EQ(UsbHidBus_Transmit(&bus, nullptr, 4U), STATUS_ERR_PARAM);
    EXPECT_EQ(UsbHidBus_Transmit(&bus, tx, 65U), STATUS_ERR_PARAM);

    EXPECT_EQ(UsbHidBus_Transmit(&bus, tx, 4U), STATUS_OK);
    EXPECT_EQ(hw.tx_count, 1U);
    EXPECT_EQ(hw.last_tx_len, 4U);
    EXPECT_EQ(hw.last_tx[0], 0x55U);

    hw.tx_ready = false;
    EXPECT_EQ(UsbHidBus_Transmit(&bus, tx, 4U), STATUS_ERR_BUSY);

    hw.tx_ready = true;
    hw.tx_ok = false;
    EXPECT_EQ(UsbHidBus_Transmit(&bus, tx, 4U), STATUS_ERR_HARDWARE);

    UsbHidBus_Stats_t stats{};
    UsbHidBus_GetStats(&bus, &stats);
    EXPECT_EQ(stats.tx_reports_total, 1U);
    EXPECT_EQ(stats.tx_bytes_total, 4U);
    EXPECT_EQ(stats.tx_busy_rejected, 1U);
    EXPECT_EQ(stats.tx_hw_errors, 1U);
}

TEST(UsbHidBusTest, ReceivesQueueReportsDetectsOverflowAndNotifiesCallback) {
    FakeUsbHidHw hw{};
    UsbHidBus_t bus{};
    uint8_t rx_buf[kTestSlots * 64U]{};
    UsbHidBus_SlotMeta_t rx_meta[kTestSlots]{};
    UsbHidBus_Config_t cfg{&kFakeUsbOps, &hw, 64U, rx_buf, rx_meta, kTestSlots};
    ASSERT_EQ(UsbHidBus_Init(&bus, &cfg), STATUS_OK);
    ASSERT_EQ(UsbHidBus_Start(&bus), STATUS_OK);

    RxCallbackSpy spy{};
    UsbHidBus_BindRxNotify(&bus, onRxNotify, &spy);

    const size_t capacity = kTestSlots - 1U;
    for (uint8_t i = 0U; i < capacity + 2U; ++i) {
        uint8_t pkt[8] = {i, 1U, 2U, 3U, 4U, 5U, 6U, 7U};
        UsbHidBus_OnRxReport_ISR(&bus, pkt, sizeof(pkt), 100U + i);
    }

    EXPECT_EQ(UsbHidBus_GetRxPendingCount(&bus), capacity);
    EXPECT_EQ(spy.count, capacity + 2U);

    UsbHidBus_Stats_t stats{};
    UsbHidBus_GetStats(&bus, &stats);
    EXPECT_EQ(stats.rx_reports_total, capacity);
    EXPECT_EQ(stats.rx_overflow_dropped, 2U);

    uint8_t out_data[64]{};
    uint16_t out_len = 0U;
    uint32_t out_ts = 0U;
    ASSERT_TRUE(UsbHidBus_Receive(&bus, out_data, sizeof(out_data), &out_len, &out_ts));
    EXPECT_EQ(out_len, 8U);
    EXPECT_EQ(out_data[0], 0U);
    EXPECT_EQ(out_ts, 100U);

    UsbHidBus_FlushRx(&bus);
    EXPECT_EQ(UsbHidBus_GetRxPendingCount(&bus), 0U);
    EXPECT_FALSE(UsbHidBus_Receive(&bus, out_data, sizeof(out_data), &out_len, &out_ts));
}

TEST(UsbHidBusTest, SupportsCoexistingFs64AndHs512InstancesAndWraparound) {
    FakeUsbHidHw hw_fs{};
    FakeUsbHidHw hw_hs{};
    UsbHidBus_t bus_fs{};
    UsbHidBus_t bus_hs{};

    uint8_t rx_fs[4U * 64U]{};
    UsbHidBus_SlotMeta_t meta_fs[4U]{};
    uint8_t rx_hs[3U * 512U]{};
    UsbHidBus_SlotMeta_t meta_hs[3U]{};

    UsbHidBus_Config_t cfg_fs{&kFakeUsbOps, &hw_fs, 64U, rx_fs, meta_fs, 4U};
    UsbHidBus_Config_t cfg_hs{&kFakeUsbOps, &hw_hs, 512U, rx_hs, meta_hs, 3U};
    ASSERT_EQ(UsbHidBus_Init(&bus_fs, &cfg_fs), STATUS_OK);
    ASSERT_EQ(UsbHidBus_Init(&bus_hs, &cfg_hs), STATUS_OK);
    ASSERT_EQ(UsbHidBus_Start(&bus_fs), STATUS_OK);
    ASSERT_EQ(UsbHidBus_Start(&bus_hs), STATUS_OK);

    /* HS 512B 实例完整收发不截断 */
    uint8_t hs_pkt[512];
    std::memset(hs_pkt, 0xA5U, sizeof(hs_pkt));
    EXPECT_EQ(UsbHidBus_Transmit(&bus_hs, hs_pkt, sizeof(hs_pkt)), STATUS_OK);
    EXPECT_EQ(hw_hs.last_tx_len, 512U);
    UsbHidBus_OnRxReport_ISR(&bus_hs, hs_pkt, sizeof(hs_pkt), 777U);

    uint8_t out_hs[512]{};
    uint16_t hs_len = 0U;
    ASSERT_TRUE(UsbHidBus_Receive(&bus_hs, out_hs, sizeof(out_hs), &hs_len, nullptr));
    EXPECT_EQ(hs_len, 512U);
    EXPECT_EQ(out_hs[511], 0xA5U);

    /* FS 64B 实例连续多轮回绕与超长截断 */
    for (uint32_t seq = 0U; seq < 12U; ++seq) {
        uint8_t pkt[4] = {static_cast<uint8_t>(seq), 0xAAU, 0x55U, 0xEFU};
        UsbHidBus_OnRxReport_ISR(&bus_fs, pkt, sizeof(pkt), 1000U + seq);
        uint8_t out_fs[64]{};
        uint16_t fs_len = 0U;
        uint32_t fs_ts = 0U;
        ASSERT_TRUE(UsbHidBus_Receive(&bus_fs, out_fs, sizeof(out_fs), &fs_len, &fs_ts));
        EXPECT_EQ(out_fs[0], static_cast<uint8_t>(seq));
        EXPECT_EQ(fs_ts, 1000U + seq);
    }

    UsbHidBus_ResetStats(&bus_fs);
    UsbHidBus_Stats_t stats{};
    UsbHidBus_GetStats(&bus_fs, &stats);
    EXPECT_EQ(stats.rx_reports_total, 0U);

    ASSERT_EQ(UsbHidBus_Stop(&bus_fs), STATUS_OK);
    UsbHidBus_OnRxReport_ISR(&bus_fs, hs_pkt, 64U, 999U);
    EXPECT_EQ(UsbHidBus_GetRxPendingCount(&bus_fs), 0U);
}

}  // namespace
