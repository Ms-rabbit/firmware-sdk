#include "sdk/encoder/kth7823_hw.h"
#include "sdk/motor/pwm_motor_hw.h"
#include "sdk/motor/tmc6460_hw.h"
#include "sdk/periph/pwm_fan_hw.h"
#include "sdk/periph/rgb_led_hw.h"
#include "sdk/temperature/temp_hw.h"

static bool dummy_kth_xfer(void *ctx, uint16_t tx_val, uint16_t *p_rx_val) {
    (void)ctx;
    (void)tx_val;
    if (p_rx_val != NULL) {
        *p_rx_val = 0U;
    }
    return true;
}

static bool dummy_tmc_xfer(void *ctx, uint8_t *tx_rx_buf, size_t len) {
    (void)ctx;
    (void)tx_rx_buf;
    (void)len;
    return true;
}

static void dummy_pwm_en(void *ctx, bool en) {
    (void)ctx;
    (void)en;
}
static void dummy_pwm_dir(void *ctx, bool fwd) {
    (void)ctx;
    (void)fwd;
}
static void dummy_pwm_duty(void *ctx, uint16_t duty) {
    (void)ctx;
    (void)duty;
}
static bool dummy_temp_adc(void *ctx, uint16_t *p_raw) {
    (void)ctx;
    *p_raw = 2048U;
    return true;
}
static void dummy_rgb(void *ctx, bool r, bool g, bool b) {
    (void)ctx;
    (void)r;
    (void)g;
    (void)b;
}

int main(void) {
    const Kth7823HwOps_t kth_ops = {NULL, dummy_kth_xfer};
    const Tmc6460HwOps_t tmc_ops = {NULL, dummy_tmc_xfer, NULL, NULL};
    const PwmMotorHwOps_t pwm_ops = {NULL, dummy_pwm_en, dummy_pwm_dir, dummy_pwm_duty, NULL};
    const TempHwOps_t temp_ops = {NULL, dummy_temp_adc};
    const PwmFanHwOps_t fan_ops = {NULL, dummy_pwm_duty};
    const RgbLedHwOps_t rgb_ops = {dummy_rgb};

    if (!Kth7823Hw_IsValid(&kth_ops) || !Tmc6460Hw_IsValid(&tmc_ops) ||
        !PwmMotorHw_IsValid(&pwm_ops) || !TempHw_IsValid(&temp_ops) ||
        !PwmFanHw_IsValid(&fan_ops) || !RgbLedHw_IsValid(&rgb_ops)) {
        return 1;
    }
    return 0;
}
