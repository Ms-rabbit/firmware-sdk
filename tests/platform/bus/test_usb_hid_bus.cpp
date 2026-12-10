/*!
    \file       test_usb_hid_bus.cpp
    \brief      plat::usb_hid_bus 单元测试（发送、接收队列、回绕、截断、多实例隔离与 ISR 回调）
*/
#include <gtest/gtest.h>

#include <cstring>

#include "plat/bus/usb_hid_bus.h"

namespace {

struct FakeUsbHidHw {
    bool tx_ready = true;
    bool tx_ok = true;
    uint32_t tx_count = 0U;
    uint16_t last_tx_len = 0U;
    uint8_t last_tx[64]{};
};

bool fakeSendReport(void *ctx, const uint8_t *report, uint16_t len) {
    auto *hw = static_cast<FakeUsbHidHw *>(ctx);
    if (!hw->tx_ok) {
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
    uint8_t last_first_byte = 0U;
};

void onRxNotify(void *ctx, const uint8_t *report, uint16_t len, uint32_t ts_ms) {
    auto *spy = static_cast<RxCallbackSpy *>(ctx);
    spy->count++;
    spy->last_len = len;
    spy->last_ts = ts_ms;
    spy->last_first_byte = (len > 0U) ? report[0] : 0U;
}

TEST(UsbHidBusTest, RejectsInvalidInitAndSendsReport) {
    FakeUsbHidHw hw{};
    UsbHidBus_t bus{};

    EXPECT_EQ(UsbHidBus_Init(&bus, nullptr), USB_HID_BUS_ERR_PARAM);

    UsbHidBus_Config_t bad_size_cfg{&kFakeUsbOps, &hw, PLAT_USB_HID_MAX_REPORT_SIZE + 1U};
    EXPECT_EQ(UsbHidBus_Init(&bus, &bad_size_cfg), USB_HID_BUS_ERR_PARAM);

    UsbHidBus_Config_t cfg{&kFakeUsbOps, &hw, 64U};
    ASSERT_EQ(UsbHidBus_Init(&bus, &cfg), USB_HID_BUS_OK);
    EXPECT_TRUE(UsbHidBus_IsInitialized(&bus));
    EXPECT_FALSE(UsbHidBus_IsReady(&bus));

    const uint8_t tx[4] = {0x55U, 0xAAU, 0x10U, 0x20U};
    EXPECT_EQ(UsbHidBus_SendReport(&bus, tx, 4U), USB_HID_BUS_ERR_PARAM);

    ASSERT_EQ(UsbHidBus_Start(&bus), USB_HID_BUS_OK);
    EXPECT_TRUE(UsbHidBus_IsReady(&bus));

    EXPECT_EQ(UsbHidBus_SendReport(&bus, tx, 0U), USB_HID_BUS_ERR_PARAM);
    EXPECT_EQ(UsbHidBus_SendReport(&bus, nullptr, 4U), USB_HID_BUS_ERR_PARAM);
    EXPECT_EQ(UsbHidBus_SendReport(&bus, tx, 65U), USB_HID_BUS_ERR_PARAM);

    EXPECT_EQ(UsbHidBus_SendReport(&bus, tx, 4U), USB_HID_BUS_OK);
    EXPECT_EQ(hw.tx_count, 1U);
    EXPECT_EQ(hw.last_tx_len, 4U);
    EXPECT_EQ(hw.last_tx[0], 0x55U);

    hw.tx_ready = false;
    EXPECT_EQ(UsbHidBus_SendReport(&bus, tx, 4U), USB_HID_BUS_ERR_BUSY);

    hw.tx_ready = true;
    hw.tx_ok = false;
    EXPECT_EQ(UsbHidBus_SendReport(&bus, tx, 4U), USB_HID_BUS_ERR_HARDWARE);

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
    UsbHidBus_Config_t cfg{&kFakeUsbOps, &hw, 64U};
    ASSERT_EQ(UsbHidBus_Init(&bus, &cfg), USB_HID_BUS_OK);
    ASSERT_EQ(UsbHidBus_Start(&bus), USB_HID_BUS_OK);

    RxCallbackSpy spy{};
    UsbHidBus_RegisterRxNotifyCallback(&bus, onRxNotify, &spy);

    for (uint8_t i = 0U; i < PLAT_USB_HID_RX_QUEUE_DEPTH + 2U; ++i) {
        uint8_t pkt[8] = {i, 1U, 2U, 3U, 4U, 5U, 6U, 7U};
        UsbHidBus_OnRxReport_ISR(&bus, pkt, sizeof(pkt), 100U + i);
    }

    EXPECT_EQ(UsbHidBus_GetRxPendingCount(&bus), PLAT_USB_HID_RX_QUEUE_DEPTH);
    EXPECT_EQ(spy.count, PLAT_USB_HID_RX_QUEUE_DEPTH + 2U);

    UsbHidBus_Stats_t stats{};
    UsbHidBus_GetStats(&bus, &stats);
    EXPECT_EQ(stats.rx_reports_total, PLAT_USB_HID_RX_QUEUE_DEPTH);
    EXPECT_EQ(stats.rx_overflow_dropped, 2U);

    UsbHidBus_Report_t out{};
    ASSERT_EQ(UsbHidBus_PopRxReport(&bus, &out), USB_HID_BUS_OK);
    EXPECT_EQ(out.len, 8U);
    EXPECT_EQ(out.data[0], 0U);
    EXPECT_EQ(out.timestamp_ms, 100U);

    UsbHidBus_FlushRx(&bus);
    EXPECT_EQ(UsbHidBus_GetRxPendingCount(&bus), 0U);
    EXPECT_EQ(UsbHidBus_PopRxReport(&bus, &out), USB_HID_BUS_ERR_EMPTY);
}

TEST(UsbHidBusTest, RingBufferWraparoundAndStatsReset) {
    FakeUsbHidHw hw{};
    UsbHidBus_t bus{};
    UsbHidBus_Config_t cfg{&kFakeUsbOps, &hw, 64U};
    ASSERT_EQ(UsbHidBus_Init(&bus, &cfg), USB_HID_BUS_OK);
    ASSERT_EQ(UsbHidBus_Start(&bus), USB_HID_BUS_OK);

    /* 连续 3 轮跨队列边界收发，验证环形游标回绕无丢包、无错位 */
    for (uint32_t seq = 0U; seq < (PLAT_USB_HID_RX_QUEUE_DEPTH * 3U); ++seq) {
        uint8_t pkt[4] = {static_cast<uint8_t>(seq & 0xFFU), 0xAAU, 0x55U, 0xEFU};
        UsbHidBus_OnRxReport_ISR(&bus, pkt, sizeof(pkt), 1000U + seq);
        ASSERT_EQ(UsbHidBus_GetRxPendingCount(&bus), 1U);

        UsbHidBus_Report_t out{};
        ASSERT_EQ(UsbHidBus_PopRxReport(&bus, &out), USB_HID_BUS_OK);
        EXPECT_EQ(out.len, 4U);
        EXPECT_EQ(out.data[0], static_cast<uint8_t>(seq & 0xFFU));
        EXPECT_EQ(out.timestamp_ms, 1000U + seq);
    }

    UsbHidBus_Stats_t stats{};
    UsbHidBus_GetStats(&bus, &stats);
    EXPECT_EQ(stats.rx_reports_total, PLAT_USB_HID_RX_QUEUE_DEPTH * 3U);
    EXPECT_EQ(stats.rx_overflow_dropped, 0U);

    UsbHidBus_ResetStats(&bus);
    UsbHidBus_GetStats(&bus, &stats);
    EXPECT_EQ(stats.rx_reports_total, 0U);
    EXPECT_EQ(stats.rx_bytes_total, 0U);
}

TEST(UsbHidBusTest, StopIgnoresIsrClampsOversizedRxAndIsolatesInstances) {
    FakeUsbHidHw hw_a{};
    FakeUsbHidHw hw_b{};
    UsbHidBus_t bus_a{};
    UsbHidBus_t bus_b{};

    UsbHidBus_Config_t cfg_a{&kFakeUsbOps, &hw_a, 16U};
    UsbHidBus_Config_t cfg_b{&kFakeUsbOps, &hw_b, 64U};
    ASSERT_EQ(UsbHidBus_Init(&bus_a, &cfg_a), USB_HID_BUS_OK);
    ASSERT_EQ(UsbHidBus_Init(&bus_b, &cfg_b), USB_HID_BUS_OK);
    ASSERT_EQ(UsbHidBus_Start(&bus_a), USB_HID_BUS_OK);
    ASSERT_EQ(UsbHidBus_Start(&bus_b), USB_HID_BUS_OK);

    /* 超过 report_size(16) 的接收报文应被安全截断到 16B，不越界 */
    uint8_t big_pkt[32];
    std::memset(big_pkt, 0x5AU, sizeof(big_pkt));
    UsbHidBus_OnRxReport_ISR(&bus_a, big_pkt, sizeof(big_pkt), 42U);

    UsbHidBus_Report_t out{};
    ASSERT_EQ(UsbHidBus_PopRxReport(&bus_a, &out), USB_HID_BUS_OK);
    EXPECT_EQ(out.len, 16U);
    EXPECT_EQ(out.data[15], 0x5AU);
    EXPECT_EQ(UsbHidBus_GetRxPendingCount(&bus_b), 0U);

    /* Stop 后忽略 ISR 注入与发送 */
    ASSERT_EQ(UsbHidBus_Stop(&bus_a), USB_HID_BUS_OK);
    EXPECT_FALSE(UsbHidBus_IsReady(&bus_a));
    UsbHidBus_OnRxReport_ISR(&bus_a, big_pkt, 8U, 50U);
    EXPECT_EQ(UsbHidBus_GetRxPendingCount(&bus_a), 0U);
    EXPECT_EQ(UsbHidBus_SendReport(&bus_a, big_pkt, 8U), USB_HID_BUS_ERR_PARAM);
}

}  // namespace
