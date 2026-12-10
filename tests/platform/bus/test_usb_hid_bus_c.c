/*!
    \file       test_usb_hid_bus_c.c
    \brief      plat::usb_hid_bus 纯 C11 严格兼容编译门禁测试
*/
#include "plat/bus/usb_hid_bus.h"

static bool fake_send_report(void *ctx, const uint8_t *report, uint16_t len) {
    (void)ctx;
    (void)report;
    return len > 0U;
}

int main(void) {
    const UsbHidHwOps_t ops = {
        .send_report = fake_send_report,
        .is_tx_ready = NULL,
    };
    UsbHidBus_Config_t cfg = {
        .hw_ops = &ops,
        .hw_ctx = NULL,
        .report_size = 64U,
    };
    UsbHidBus_t bus;
    if (UsbHidBus_Init(&bus, &cfg) != USB_HID_BUS_OK) {
        return 1;
    }
    if (UsbHidBus_Start(&bus) != USB_HID_BUS_OK) {
        return 2;
    }
    const uint8_t payload[4] = {0x55U, 0xAAU, 0x01U, 0x02U};
    if (UsbHidBus_SendReport(&bus, payload, 4U) != USB_HID_BUS_OK) {
        return 3;
    }
    return 0;
}
