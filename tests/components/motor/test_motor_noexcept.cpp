/*!
    \file       test_motor_noexcept.cpp
    \brief      C++17 (-fno-exceptions -fno-rtti -Wall -Wextra -Werror) sdk::motor 编译链接门禁
*/
#include "sdk/motor/gaia_motor_driver.hpp"
#include <cstdio>

namespace {

bool nopStartRx(void*, uint8_t*, uint16_t) { return true; }
bool nopStartTx(void*, const uint8_t*, uint16_t) { return true; }
bool nopWireDone(void*) { return true; }
uint16_t nopCursor(void*) { return 0U; }

constexpr UartHwOps_t kNopUartOps{nopStartRx, nopStartTx, nopWireDone, nopCursor};

} // namespace

int main()
{
    UartBus_t              bus{};
    const UartBus_Config_t cfg{&kNopUartOps, nullptr, 500000U, true};
    if ((UartBus_Init(&bus, &cfg) != UART_BUS_OK) || (UartBus_Start(&bus) != UART_BUS_OK))
    {
        return 1;
    }

    sdk::motor::GaiaMotorDriver drv{bus};
    if (drv.init() != sdk::motor::InitResult::Success)
    {
        return 2;
    }
    drv.poll(10U);
    if (drv.controlState() != sdk::motor::ControlState::Standby)
    {
        return 3;
    }

    std::puts("PASS: test_motor_noexcept");
    return 0;
}
