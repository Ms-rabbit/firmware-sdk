/*!
    \file       test_sensors_noexcept.cpp
    \brief      C++17 (-fno-exceptions -fno-rtti -Wall -Wextra -Werror) 传感器驱动编译链接门禁
*/
#include "sdk/encoder/ma600.hpp"
#include "sdk/strain/strain_bridge.hpp"
#include <cstdio>

namespace {

void nopSetCs(void *, bool) {}
void nopDelayUs(void *, uint32_t) {}
bool nopTransfer(void *, uint16_t, uint16_t *rx) {
    if (rx != nullptr) {
        *rx = 1000U;
    }
    return true;
}

bool nopGetAdc(void *, uint8_t, uint16_t *out) {
    if (out != nullptr) {
        *out = 2048U;
    }
    return true;
}
bool nopSetDac(void *, uint8_t, uint16_t) {
    return true;
}
void nopDelayMs(void *, uint32_t) {}

constexpr Ma600HwOps_t kMaOps{nullptr, nopSetCs, nopDelayUs, nopTransfer, nullptr, nullptr};
constexpr StrainHwOps_t kStOps{nullptr, nopGetAdc, nopSetDac, nopDelayMs};

}  // namespace

int main() {
    sdk::encoder::Ma600 enc{kMaOps};
    sdk::strain::StrainBridge<2U> bridge{kStOps};

    if (!enc.init() || !bridge.init(false)) {
        return 1;
    }
    bridge.feedRawSample(0U, 2100U);
    bridge.update();
    if (bridge.channelCount() != 2U) {
        return 2;
    }
    std::puts("PASS: test_sensors_noexcept");
    return 0;
}
