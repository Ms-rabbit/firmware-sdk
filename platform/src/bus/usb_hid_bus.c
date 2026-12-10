/*!
    \file       usb_hid_bus.c
    \brief      通用无 OS 依赖 USB CustomHID 逻辑总线中间件实现 (C11)
*/
#include "plat/bus/usb_hid_bus.h"

#include <string.h>

static size_t s_next_slot(size_t idx) {
    return (idx + 1U) % (PLAT_USB_HID_RX_QUEUE_DEPTH + 1U);
}

UsbHidBus_Result_t UsbHidBus_Init(UsbHidBus_t *p_bus, const UsbHidBus_Config_t *p_cfg) {
    if ((p_bus == NULL) || (p_cfg == NULL) || !UsbHidHw_IsValid(p_cfg->hw_ops)) {
        return USB_HID_BUS_ERR_PARAM;
    }

    uint16_t report_size = p_cfg->report_size;
    if (report_size == 0U) {
        report_size = PLAT_USB_HID_MAX_REPORT_SIZE;
    }
    if (report_size > PLAT_USB_HID_MAX_REPORT_SIZE) {
        return USB_HID_BUS_ERR_PARAM;
    }

    memset(p_bus, 0, sizeof(*p_bus));
    p_bus->config = *p_cfg;
    p_bus->config.report_size = report_size;
    p_bus->is_initialized = true;
    p_bus->is_started = false;
    return USB_HID_BUS_OK;
}

UsbHidBus_Result_t UsbHidBus_Start(UsbHidBus_t *p_bus) {
    if ((p_bus == NULL) || !p_bus->is_initialized) {
        return USB_HID_BUS_ERR_PARAM;
    }
    p_bus->rx_head = 0U;
    p_bus->rx_tail = 0U;
    p_bus->is_started = true;
    return USB_HID_BUS_OK;
}

UsbHidBus_Result_t UsbHidBus_Stop(UsbHidBus_t *p_bus) {
    if ((p_bus == NULL) || !p_bus->is_initialized) {
        return USB_HID_BUS_ERR_PARAM;
    }
    p_bus->is_started = false;
    return USB_HID_BUS_OK;
}

bool UsbHidBus_IsInitialized(const UsbHidBus_t *p_bus) {
    return (p_bus != NULL) && p_bus->is_initialized;
}

bool UsbHidBus_IsReady(const UsbHidBus_t *p_bus) {
    return (p_bus != NULL) && p_bus->is_initialized && p_bus->is_started;
}

UsbHidBus_Result_t UsbHidBus_SendReport(UsbHidBus_t *p_bus, const uint8_t *p_data, uint16_t len) {
    if ((p_bus == NULL) || (p_data == NULL) || (len == 0U) || !p_bus->is_initialized ||
        !p_bus->is_started || (len > p_bus->config.report_size)) {
        return USB_HID_BUS_ERR_PARAM;
    }

    if ((p_bus->config.hw_ops->is_tx_ready != NULL) &&
        !p_bus->config.hw_ops->is_tx_ready(p_bus->config.hw_ctx)) {
        p_bus->stats.tx_busy_rejected++;
        return USB_HID_BUS_ERR_BUSY;
    }

    if (!p_bus->config.hw_ops->send_report(p_bus->config.hw_ctx, p_data, len)) {
        p_bus->stats.tx_hw_errors++;
        return USB_HID_BUS_ERR_HARDWARE;
    }

    p_bus->stats.tx_reports_total++;
    p_bus->stats.tx_bytes_total += (uint32_t)len;
    return USB_HID_BUS_OK;
}

UsbHidBus_Result_t UsbHidBus_PopRxReport(UsbHidBus_t *p_bus, UsbHidBus_Report_t *p_out_report) {
    if ((p_bus == NULL) || (p_out_report == NULL) || !p_bus->is_initialized) {
        return USB_HID_BUS_ERR_PARAM;
    }

    const size_t tail = p_bus->rx_tail;
    if (tail == p_bus->rx_head) {
        return USB_HID_BUS_ERR_EMPTY;
    }

    *p_out_report = p_bus->rx_ring[tail];
    p_bus->rx_tail = s_next_slot(tail);
    return USB_HID_BUS_OK;
}

size_t UsbHidBus_GetRxPendingCount(const UsbHidBus_t *p_bus) {
    if ((p_bus == NULL) || !p_bus->is_initialized) {
        return 0U;
    }
    const size_t cap = PLAT_USB_HID_RX_QUEUE_DEPTH + 1U;
    const size_t head = p_bus->rx_head;
    const size_t tail = p_bus->rx_tail;
    return (head >= tail) ? (head - tail) : (cap - (tail - head));
}

void UsbHidBus_FlushRx(UsbHidBus_t *p_bus) {
    if ((p_bus == NULL) || !p_bus->is_initialized) {
        return;
    }
    p_bus->rx_tail = p_bus->rx_head;
}

void UsbHidBus_RegisterRxNotifyCallback(UsbHidBus_t *p_bus, UsbHidBus_RxNotifyCallback_t cb,
                                        void *user_ctx) {
    if ((p_bus == NULL) || !p_bus->is_initialized) {
        return;
    }
    p_bus->rx_notify_cb = cb;
    p_bus->rx_cb_ctx = user_ctx;
}

void UsbHidBus_GetStats(const UsbHidBus_t *p_bus, UsbHidBus_Stats_t *p_out_stats) {
    if ((p_bus == NULL) || (p_out_stats == NULL) || !p_bus->is_initialized) {
        return;
    }
    *p_out_stats = p_bus->stats;
}

void UsbHidBus_ResetStats(UsbHidBus_t *p_bus) {
    if ((p_bus == NULL) || !p_bus->is_initialized) {
        return;
    }
    memset(&p_bus->stats, 0, sizeof(p_bus->stats));
}

void UsbHidBus_OnRxReport_ISR(UsbHidBus_t *p_bus, const uint8_t *p_report, uint16_t len,
                              uint32_t now_ms) {
    if ((p_bus == NULL) || (p_report == NULL) || (len == 0U) || !p_bus->is_initialized ||
        !p_bus->is_started) {
        return;
    }

    const uint16_t copy_len = (len <= p_bus->config.report_size) ? len : p_bus->config.report_size;

    const size_t head = p_bus->rx_head;
    const size_t next = s_next_slot(head);
    if (next == p_bus->rx_tail) {
        p_bus->stats.rx_overflow_dropped++;
    } else {
        memcpy(p_bus->rx_ring[head].data, p_report, copy_len);
        p_bus->rx_ring[head].len = copy_len;
        p_bus->rx_ring[head].timestamp_ms = now_ms;
        p_bus->rx_head = next;
        p_bus->stats.rx_reports_total++;
        p_bus->stats.rx_bytes_total += (uint32_t)copy_len;
    }

    if (p_bus->rx_notify_cb != NULL) {
        p_bus->rx_notify_cb(p_bus->rx_cb_ctx, p_report, copy_len, now_ms);
    }
}
