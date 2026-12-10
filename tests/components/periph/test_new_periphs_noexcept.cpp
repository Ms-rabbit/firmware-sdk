/*!
    \file       test_new_periphs_noexcept.cpp
    \brief      C++17 (-fno-exceptions -fno-rtti -Wall -Wextra -Werror) 新增外设与传感器组件编译门禁
*/
#include "sdk/encoder/kth7823.hpp"
#include "sdk/motor/pwm_motor_driver.hpp"
#include "sdk/motor/tmc6460_motor_driver.hpp"
#include "sdk/periph/pwm_fan.hpp"
#include "sdk/periph/rgb_led.hpp"
#include "sdk/temperature/ntc_sensor.hpp"

#include <cstdio>

namespace {

bool nopKthXfer(void *, uint16_t, uint16_t *p_rx) {
    if (p_rx != nullptr) {
        *p_rx = 16384U;
    }
    return true;
}

bool nopTmcSpi(void *, uint8_t *buf, size_t len) {
    if ((buf != nullptr) && (len == 6U)) {
        buf[2] = 0x64U;
        buf[3] = 0x60U;
        buf[4] = 0x00U;
        buf[5] = 0x01U;
    }
    return true;
}

void nopEnable(void *, bool) {}
void nopDir(void *, bool) {}
void nopDuty(void *, uint16_t) {}
bool nopTempRead(void *, uint16_t *out) {
    if (out != nullptr) {
        *out = 2048U;
    }
    return true;
}
void nopRgbSet(void *, bool, bool, bool) {}

}  // namespace

int main() {
    const Kth7823HwOps_t kth_ops{nullptr, nopKthXfer};
    sdk::encoder::Kth7823 kth(kth_ops, nullptr, sdk::encoder::Kth7823Config{});
    if (!kth.init()) {
        return 1;
    }

    const Tmc6460HwOps_t tmc_ops{nullptr, nopTmcSpi, nopEnable, nullptr};
    sdk::motor::Tmc6460Config tmc_cfg{};
    tmc_cfg.expected_chip_id = 0x64600001U;
    sdk::motor::Tmc6460MotorDriver tmc(tmc_ops, nullptr, tmc_cfg);
    if (tmc.init() != sdk::motor::InitResult::Success) {
        return 2;
    }

    const PwmMotorHwOps_t pwm_ops{nullptr, nopEnable, nopDir, nopDuty, nullptr};
    sdk::motor::PwmMotorDriver pwm(pwm_ops, nullptr, sdk::motor::PwmMotorConfig{});
    if (pwm.init() != sdk::motor::InitResult::Success) {
        return 3;
    }

    const TempHwOps_t temp_ops{nullptr, nopTempRead};
    sdk::temperature::NtcSensor ntc(temp_ops, nullptr, sdk::temperature::NtcSensorConfig{});
    if (!ntc.init() || !ntc.sample()) {
        return 4;
    }

    const PwmFanHwOps_t fan_ops{nullptr, nopDuty};
    sdk::periph::PwmFan fan(fan_ops, nullptr, sdk::periph::PwmFanConfig{});
    if (!fan.init()) {
        return 5;
    }

    const RgbLedHwOps_t rgb_ops{nopRgbSet};
    sdk::periph::RgbLed rgb(rgb_ops, nullptr);
    if (!rgb.setColor(sdk::periph::RgbColor::Green)) {
        return 6;
    }

    std::puts("PASS: test_new_periphs_noexcept");
    return 0;
}
